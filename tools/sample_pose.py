#!/usr/bin/env python3
import re
import subprocess
import sys
import time


POSE_RE = re.compile(
    r"Pose \[ XYZ \(m\) \] \[ RPY \(rad\) \]:\s*\n\s*\[([^\]]+)\]\s*\n\s*\[([^\]]+)\]"
)


def query_pose(args):
    result = subprocess.run(
        ["ign", "model"] + args,
        capture_output=True,
        text=True,
    )
    matches = POSE_RE.findall(result.stdout)
    if not matches:
        return None
    xyz_text, rpy_text = matches[-1]
    xyz = [float(value) for value in xyz_text.split()]
    rpy = [float(value) for value in rpy_text.split()]
    return xyz, rpy


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rate = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    end = time.time() + duration
    print("time,px,py,pz,lx,ly,lz,dist")
    while time.time() < end:
        parcel = query_pose(["-m", "parcel_hn", "-p"])
        finger = query_pose(["-m", "abb_irb1200", "-l", "gripper_left_finger"])
        if parcel and finger:
            p = parcel[0]
            f = finger[0]
            dist = ((p[0] - f[0]) ** 2 + (p[1] - f[1]) ** 2 + (p[2] - f[2]) ** 2) ** 0.5
            print(
                f"{time.time():.3f},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f},"
                f"{f[0]:.6f},{f[1]:.6f},{f[2]:.6f},{dist:.6f}",
                flush=True,
            )
        time.sleep(1.0 / rate)


if __name__ == "__main__":
    main()
