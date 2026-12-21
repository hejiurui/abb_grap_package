#!/usr/bin/env python3
import csv
import statistics
import sys


def main():
    path = sys.argv[1]
    start = float(sys.argv[2])
    end = float(sys.argv[3])
    rows = []
    with open(path) as handle:
        for row in csv.DictReader(handle):
            rows.append({key: float(value) for key, value in row.items()})
    segment = [row for row in rows if start <= row["time"] <= end]
    print("samples:", len(segment))
    if not segment:
        return
    distances = [row["dist"] for row in segment]
    print(
        "dist min/max/mean/std:",
        min(distances),
        max(distances),
        statistics.mean(distances),
        statistics.pstdev(distances),
    )
    for axis in ("px", "py", "pz"):
        values = [row[axis] for row in segment]
        print(f"{axis} range: {min(values):.6f} .. {max(values):.6f}")
    for row in segment:
        print(
            f"{row['time']:.1f} p=({row['px']:.3f},{row['py']:.3f},{row['pz']:.3f}) "
            f"f=({row['lx']:.3f},{row['ly']:.3f},{row['lz']:.3f}) d={row['dist']:.4f}"
        )


if __name__ == "__main__":
    main()
