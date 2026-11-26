#!/usr/bin/env python3
"""Relaunch the simulation and record the latched MissionResult for each trial."""

import argparse
import csv
import os
import re
import signal
import subprocess
import time
from pathlib import Path


FIELDS = ("trial", "confirmed", "timed_out", "victim_found",
          "detection_time_sec", "confirmation_time_sec")


def value(text, name, default=""):
    match = re.search(rf"^{name}:\s*(.+)$", text, re.MULTILINE)
    return match.group(1).strip() if match else default


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--output", type=Path, default=Path("trial_results.csv"))
    parser.add_argument("--timeout", type=float, default=330.0)
    args = parser.parse_args()
    rows = []
    root = Path(__file__).resolve().parents[1]
    for trial in range(1, args.trials + 1):
        launch = subprocess.Popen(
            [str(root / "run.sh"), "use_rviz:=false"],
            start_new_session=True,
        )
        try:
            time.sleep(8.0)
            result = subprocess.run(
                ["ros2", "topic", "echo", "--once", "/mission/result",
                 "project_status/msg/MissionResult"],
                text=True, capture_output=True, timeout=args.timeout, check=True,
            ).stdout
            rows.append({"trial": trial, **{field: value(result, field) for field in FIELDS[1:]}})
        except (subprocess.TimeoutExpired, subprocess.CalledProcessError) as exc:
            rows.append({"trial": trial, "confirmed": "false", "timed_out": "runner_error",
                         "victim_found": "", "detection_time_sec": "",
                         "confirmation_time_sec": str(args.timeout)})
            print(f"trial {trial} did not return a result: {exc}")
        finally:
            # The launch process owns a new process group, so Gazebo and all ROS
            # children are stopped together before the next independent trial.
            try:
                os.killpg(launch.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                launch.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGTERM)
        with args.output.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
