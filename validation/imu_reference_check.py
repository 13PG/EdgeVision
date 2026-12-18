#!/usr/bin/env python3
"""Exercise the monitor's IMU reference lifecycle with synthetic IIO files."""

import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import subprocess
import tempfile
import time
import urllib.error
import urllib.request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("--port", type=int, default=18675)
    args = parser.parse_args()
    base = f"http://127.0.0.1:{args.port}"
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    tilted = (10000, 0, 12952)
    level = (0, 0, 16384)

    def read(path):
        with urllib.request.urlopen(base + path, timeout=2) as response:
            return json.load(response)

    with tempfile.TemporaryDirectory(prefix="ev-imu-reference-") as directory:
        root = Path(directory)
        reference = root / "imu-reference"
        imu = root / "imu"
        imu.mkdir()
        (imu / "in_accel_scale").write_text("0.00059855\n")
        leds = root / "leds"
        for label in ("gpio1a4", "gpio1b0"):
            pin = leds / label / "brightness"
            pin.parent.mkdir(parents=True)
            pin.write_text("0\n")

        def pose(values):
            for axis, value in zip("xyz", values):
                path = imu / f"in_accel_{axis}_raw"
                temporary = path.with_suffix(".tmp")
                temporary.write_text(f"{value}\n")
                temporary.replace(path)

        @contextmanager
        def monitor(stage):
            log_path = root / f"{stage}.log"
            with log_path.open("w") as log:
                proc = subprocess.Popen([
                    args.binary, "monitor", "/dev/null", args.model, root / stage,
                    "--preview-port", str(args.port), "--imu", imu,
                    "--imu-reference", reference, "--led-dir", leds,
                    "--config", root / "defaults.conf",
                ], stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
                try:
                    yield proc
                except Exception:
                    print(log_path.read_text(errors="replace")[-2000:])
                    raise
                finally:
                    proc.terminate()
                    proc.wait(timeout=10)

        def wait(check):
            deadline = time.monotonic() + 12
            while time.monotonic() < deadline:
                try:
                    result = check(read("/status"))
                    if result:
                        return
                except (OSError, urllib.error.URLError):
                    pass
                time.sleep(.1)
            raise RuntimeError("Timed out waiting for IMU or alarm state")

        def ready(status):
            return status["imu_state"] == "ready" and status["imu_reference_saved"]

        def event(kind):
            rows = read("/events")["events"]
            return next(row for row in rows if row.get("source") == "motion" and row["type"] == kind)

        pose(tilted)
        with monitor("tilted-start"):
            wait(lambda state: ready(state) and state["alarm"] == "standby")
            baseline = reference.read_text()
            assert baseline.splitlines()[0] == "EVIMU1 " + boot
            assert float(baseline.splitlines()[1].split()[0]) > 5
            pose(level)
            wait(lambda state: state["alarm"] == "unacknowledged")
            wait(lambda _: any(row.get("type") == "entered" for row in read("/events")["events"]))
            assert event("entered")["angle_deg"] > 30
            print("TILTED_START_IS_ZERO_LEVEL_CHANGE_ALARMS")

        with monitor("same-boot-restart"):
            wait(lambda state: ready(state) and state["alarm"] == "unacknowledged")
            assert reference.read_text() == baseline
            pose(tilted)
            wait(lambda state: state["alarm"] == "standby")
            wait(lambda _: any(row.get("type") == "cleared" for row in read("/events")["events"]))
            assert event("cleared")["angle_deg"] < 8
            print("SAME_BOOT_RESTART_RETAINS_REFERENCE_RETURN_CLEARS")

        reference.write_text(baseline.replace(boot, "00000000-0000-0000-0000-000000000000", 1))
        pose(level)
        with monitor("different-boot-id"):
            wait(lambda state: ready(state) and state["alarm"] == "standby")
            assert reference.read_text().splitlines()[0] == "EVIMU1 " + boot
            assert abs(float(reference.read_text().splitlines()[1].split()[0])) < .01
            assert not read("/events")["events"]
            print("OLD_BOOT_REFERENCE_IGNORED_NEW_POSE_RECORDED")


if __name__ == "__main__":
    main()
