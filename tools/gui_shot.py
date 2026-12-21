#!/usr/bin/env python3
import subprocess
import sys
import time


def main():
    if len(sys.argv) not in (2, 4):
        print("usage: gui_shot.py output_directory [count interval_seconds]")
        return 1
    path = sys.argv[1]
    count = int(sys.argv[2]) if len(sys.argv) == 4 else 1
    interval = float(sys.argv[3]) if len(sys.argv) == 4 else 0.0
    request = f'data: "{path}"'
    for index in range(count):
        result = subprocess.run(
            [
                "ign", "service", "-s", "/gui/screenshot",
                "--reqtype", "ignition.msgs.StringMsg",
                "--reptype", "ignition.msgs.Boolean",
                "--timeout", "8000", "--req", request,
            ],
            text=True,
            stdout=subprocess.DEVNULL,
        )
        if result.returncode != 0:
            print(f"shot {index} failed", file=sys.stderr)
        if index + 1 < count and interval > 0:
            time.sleep(interval)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
