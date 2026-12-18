#!/usr/bin/env python3
"""Record an unattended on-device acceptance run for the installed services."""

import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import subprocess
import time
import urllib.request


def properties(unit):
    output = subprocess.check_output(
        ["systemctl", "show", unit, "-p", "MainPID", "-p", "NRestarts", "-p", "MemoryCurrent"],
        text=True, timeout=5,
    )
    return dict(line.split("=", 1) for line in output.splitlines())


def last_dropped():
    journal = subprocess.check_output(
        ["journalctl", "-b", "-u", "edgevision.service", "-n", "15", "--no-pager", "-o", "cat"],
        text=True, timeout=5,
    )
    matches = re.findall(r"累计跳过旧帧 (\d+)", journal)
    return int(matches[-1]) if matches else ""


def max_temperature():
    values = []
    for sensor in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
        try:
            values.append(float(sensor.read_text()) / 1000)
        except (OSError, ValueError):
            pass
    return max(values, default="")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--duration", type=int, default=28800)
    parser.add_argument("--interval", type=int, default=30)
    args = parser.parse_args()
    if args.interval <= 0 or args.duration <= 0:
        parser.error("duration and interval must be positive")
    fields = ("utc", "elapsed_s", "boot_id", "monitor_pid", "monitor_restarts",
              "monitor_memory_bytes", "rtsp_pid", "rtsp_restarts", "rtsp_memory_bytes",
              "inference_live", "inferred_frames", "storage_state", "imu_state", "camera_replaced_frames",
              "temperature_max_c", "sample_error")
    start = time.monotonic()
    previous = None
    failures = 0
    count = 0
    next_sample = 0
    with args.csv.open("x", newline="") as output:
        writer = csv.DictWriter(output, fields)
        writer.writeheader()
        while True:
            elapsed = min(round(time.monotonic() - start, 2), args.duration)
            row = dict(utc=datetime.now(timezone.utc).isoformat(), elapsed_s=elapsed)
            try:
                row["boot_id"] = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
                for name, unit in (("monitor", "edgevision.service"), ("rtsp", "edgevision-rtsp.service")):
                    value = properties(unit)
                    row[name+"_pid"] = int(value["MainPID"])
                    row[name+"_restarts"] = int(value["NRestarts"])
                    row[name+"_memory_bytes"] = value["MemoryCurrent"]
                with urllib.request.urlopen("http://127.0.0.1:8080/status", timeout=4) as response:
                    status = json.load(response)
                row.update({field: status[field] for field in ("inference_live", "inferred_frames", "storage_state", "imu_state")})
                row["camera_replaced_frames"] = last_dropped()
                row["temperature_max_c"] = max_temperature()
                identity = tuple(row[k] for k in ("boot_id", "monitor_pid", "rtsp_pid", "monitor_restarts", "rtsp_restarts"))
                if (previous and identity != previous) or not row["inference_live"] or row["storage_state"] != "ready" or not all(identity[1:3]):
                    failures += 1
                previous = identity
            except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
                row["sample_error"] = str(error)
                failures += 1
            writer.writerow(row)
            output.flush()
            count += 1
            if elapsed >= args.duration:
                break
            next_sample = min(args.duration, next_sample + args.interval)
            time.sleep(max(0, start + next_sample - time.monotonic()))
    args.csv.with_suffix(".json").write_text(json.dumps({
        "duration_seconds": args.duration, "samples": count, "failed_samples": failures,
        "result": "pass" if not failures else "review",
    }, indent=2)+"\n")


if __name__ == "__main__":
    main()
