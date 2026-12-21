#!/usr/bin/env python3
import subprocess
import sys

import numpy as np


def quaternion_from_matrix(r):
    trace = np.trace(r)
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    return np.array([x, y, z, w], dtype=float)


def main():
    if len(sys.argv) < 7:
        print("usage: set_camera.py pos_x pos_y pos_z target_x target_y target_z [camera_name]")
        return 1
    pos = np.array([float(v) for v in sys.argv[1:4]])
    target = np.array([float(v) for v in sys.argv[4:7]])
    camera = sys.argv[7] if len(sys.argv) > 7 else "scene::Camera(65527)"

    forward = target - pos
    forward /= np.linalg.norm(forward)
    left = np.cross(np.array([0.0, 0.0, 1.0]), forward)
    left /= np.linalg.norm(left)
    up = np.cross(forward, left)
    rotation = np.column_stack([forward, left, up])
    q = quaternion_from_matrix(rotation)

    request = (
        f'name: "{camera}" pose: {{position: {{x: {pos[0]:.4f}, y: {pos[1]:.4f}, '
        f'z: {pos[2]:.4f}}}, orientation: {{x: {q[0]:.6f}, y: {q[1]:.6f}, '
        f'z: {q[2]:.6f}, w: {q[3]:.6f}}}}}'
    )
    print(request)
    result = subprocess.run(
        [
            "ign", "service", "-s", "/gui/move_to/pose",
            "--reqtype", "ignition.msgs.GUICamera",
            "--reptype", "ignition.msgs.Boolean",
            "--timeout", "4000", "--req", request,
        ],
        text=True,
    )
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
