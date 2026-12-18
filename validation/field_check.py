#!/usr/bin/env python3
"""Verify a coordinated real-person and MPU6050 acceptance scenario on the board."""

import argparse
import json
from pathlib import Path
import time
import urllib.request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    base = "http://127.0.0.1:8080"
    token = Path("/etc/edgevision/ack-token").read_text().strip()
    pins = [Path("/sys/class/leds") / pin / "brightness" for pin in ("gpio1a4", "gpio1b0")]
    evidence = []

    def get(path):
        with urllib.request.urlopen(base + path, timeout=3) as response:
            return json.load(response)

    def newest(source):
        return next((event for event in get("/events")["events"] if event.get("source") == source), {})

    def has(event_id, kind):
        return any(row.get("event_id") == event_id and row.get("type") == kind
                   for row in get("/events")["events"])

    def levels():
        return [int(pin.read_text().strip()) > 0 for pin in pins]

    def wait(check, description):
        end = time.monotonic() + 120
        while time.monotonic() < end:
            item = check()
            if item:
                return item
            time.sleep(.2)
        raise RuntimeError(f"未观测到 {description}")

    def entered(source):
        event = newest(source)
        return event if event.get("type") == "entered" and levels() == [True, True] else None

    def mark(step, event_id):
        evidence.append(dict(step=step, event_id=event_id, gpio=levels(), status=get("/status")))
        print(step, event_id, levels(), flush=True)

    result = "incomplete"
    try:
        print("FIELD_WAIT_PERSON", flush=True)
        person = wait(lambda: entered("person"), "真人入侵且两路 GPIO 激活")
        person_id = person["event_id"]
        with urllib.request.urlopen(base + "/events/" + person_id + "/snapshot", timeout=3) as response:
            if response.read(2) != b"\xff\xd8":
                raise RuntimeError("事件截图无法读取")
        mark("FIELD_PERSON_ENTERED", person_id)
        request = urllib.request.Request(
            base + "/ack", data=b"", headers={"Authorization": "Bearer " + token}, method="POST",
        )
        with urllib.request.urlopen(request, timeout=3) as response:
            if not json.load(response)["ok"]:
                raise RuntimeError("远程确认失败")
        wait(lambda: has(person_id, "acknowledged") and levels() == [True, False], "确认后灯亮、蜂鸣器停")
        mark("FIELD_PERSON_ACK_READY_TILT", person_id)
        motion = wait(lambda: entered("motion") if newest("person").get("type") == "acknowledged" else None,
                      "保持入镜时触发独立的 IMU 告警")
        motion_id = motion["event_id"]
        mark("FIELD_BOTH_ACTIVE_READY_RETURN_IMU", motion_id)
        wait(lambda: has(motion_id, "cleared") and levels() == [True, False],
             "解除 IMU 风险后人员 LED 仍亮")
        mark("FIELD_IMU_CLEARED_READY_LEAVE", motion_id)
        wait(lambda: has(person_id, "cleared") and levels() == [False, False], "离开后声光均关闭")
        mark("FIELD_BOTH_CLEARED", person_id)
        result = "pass"
    finally:
        args.output.write_text(json.dumps(dict(result=result, steps=evidence), ensure_ascii=False, indent=2)+"\n")


if __name__ == "__main__":
    main()
