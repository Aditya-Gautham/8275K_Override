#!/usr/bin/env python3
"""Validate one Jerry.io LemLib v0.5 export and optionally copy it to static/.

Does not edit autonomous code, flash, launch motion, or change coordinates.
"""
import argparse
import csv
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MAX_POINTS = 2048
MAX_BYTES = 1024 * 1024


def inspect_path(data):
    if not data or len(data) > MAX_BYTES:
        raise ValueError("Path must contain between 1 byte and 1 MiB")
    text = data.decode("utf-8")
    points, stop_index, ended = [], None, False
    for raw in text.splitlines():
        line = raw.strip(" \t\r")
        if not line:
            continue
        if line == "endData":
            ended = True
            break
        if len(raw.encode("utf-8")) >= 128 or "\0" in line or len(points) >= MAX_POINTS:
            raise ValueError("Path row too long or more than 2048 points")
        fields = next(csv.reader([line]))
        if len(fields) != 3 or '"' in line or any(not re.fullmatch(
            r"\s*[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?\s*", field
        ) for field in fields):
            raise ValueError("Export as LemLib v0.5: each row must be x, y, speed")
        point = tuple(float(field) for field in fields)
        if not all(math.isfinite(x) and abs(x) <= 3.402823466e38 for x in point):
            raise ValueError("Coordinates and speed must be finite float values")
        speed = point[2]
        if not 0 <= speed <= 127 or (stop_index is not None and speed != 0):
            raise ValueError("Speed must be 0..127, with no positive speed after the zero-speed endpoint")
        if speed == 0 and stop_index is None:
            stop_index = len(points)
        points.append(point)
    if not ended or not stop_index or not any(
        math.hypot(points[i][0]-points[i-1][0], points[i][1]-points[i-1][1]) > .0001
        for i in range(1, stop_index+1)
    ):
        raise ValueError("Need a moving path, zero-speed endpoint, and endData")
    marker = "#PATH.JERRYIO-DATA "
    if marker in text:
        metadata = json.loads(text.split(marker, 1)[1])
        if metadata.get("format") != "LemLib v0.5":
            raise ValueError("Select LemLib v0.5 in Jerry.io, then export again")
    return {"points": len(points), "start": points[0][:2], "endpoint": points[stop_index][:2],
            "stop_index": stop_index, "max_speed": max(p[2] for p in points)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path)
    parser.add_argument("--name", help="C++-safe asset name without .txt, e.g. skills_curve")
    parser.add_argument("--check", action="store_true", help="Validate only; never write files")
    args = parser.parse_args()
    try:
        data = args.file.read_bytes()
        info = inspect_path(data)
        if not args.check and (not args.name or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", args.name)):
            raise ValueError("Provide --name using letters, digits and underscores; begin with a letter")
        print(f"{info['points']} points; center start {info['start']}; endpoint {info['endpoint']}; max output {info['max_speed']:g}/127")
        if args.check:
            return
        destination = ROOT / "static" / f"{args.name}.txt"
        # Never silently overwrite a teammate's path. Inspect/rename it explicitly first.
        if destination.exists():
            raise ValueError(f"Already exists: {destination}; use a different --name")
        with destination.open("xb") as stream:
            stream.write(data)
        print(f"Saved {destination}")
        print(f"At file scope: ASSET({args.name}_txt);")
        print(f"Inside your registered auton: chassis.follow({args.name}_txt, 10, 4000, true);")
        print("10-inch lookahead and 4000-ms timeout are examples, not tuned values. Set forwards=false for reverse.")
        print("Set the starting robot-center pose and nose heading explicitly. No route was enabled or modified.")
    except (OSError, ValueError, UnicodeError, csv.Error) as exc:
        parser.exit(1, f"Path rejected: {exc}\n")


if __name__ == "__main__":
    main()
