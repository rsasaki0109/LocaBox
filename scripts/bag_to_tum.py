#!/usr/bin/env python3
"""Extract a trajectory from a ROS 2 bag (.db3 or .mcap) into TUM format.

TUM format, one pose per line:  timestamp tx ty tz qx qy qz qw  (seconds, meters)

Supported topic types:
- nav_msgs/msg/Odometry, geometry_msgs/msg/PoseStamped,
  geometry_msgs/msg/PoseWithCovarianceStamped: pose as published
- sensor_msgs/msg/NavSatFix: converted to local ENU meters around --origin
  (or the first valid fix), orientation written as identity. With
  `--format lla` the fixes are written as `timestamp lat lon alt status`
  instead, for checkpoint evaluation in a projected frame.

`--geo ellipsoid` (default) is the exact WGS84 ENU frame. `--geo sphere` is the
spherical approximation the LocaBox Rig 3D sim uses: pass it together with the
sim origin 35.6812 139.7671 40.0 to put GNSS in the sim's `map` frame.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import geodesy
from bag_io import FIX_TYPE, POSE_TYPES, decode_navsatfix, decode_pose, iter_messages

EARTH_RADIUS_M = 6378137.0


def sphere_lla_to_enu(lat: float, lon: float, alt: float, origin: tuple[float, float, float]) -> tuple[float, float, float]:
    lat0, lon0, alt0 = origin
    east = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    north = math.radians(lat - lat0) * EARTH_RADIUS_M
    return east, north, alt - alt0


def extract(bag: Path, topic: str, stamp: str = "header", origin: tuple[float, float, float] | None = None,
            min_status: int = 0, geo: str = "ellipsoid", fmt: str = "tum") -> tuple[list[tuple[float, ...]], dict]:
    to_enu = geodesy.lla_to_enu if geo == "ellipsoid" else sphere_lla_to_enu
    poses: list[tuple[float, ...]] = []
    info = {"topic": topic, "type": None, "skipped_no_fix": 0, "origin": origin}
    for message in iter_messages(bag, topics={topic}):
        info["type"] = message.type
        if message.type in POSE_TYPES:
            pose = decode_pose(message.type, message.data)
            t_ns = pose.stamp if stamp == "header" else message.log_time
            poses.append((t_ns / 1e9, *pose.position, *pose.orientation))
        elif message.type == FIX_TYPE:
            fix = decode_navsatfix(message.data)
            if fix.status < min_status or any(math.isnan(v) for v in (fix.latitude, fix.longitude, fix.altitude)):
                info["skipped_no_fix"] += 1
                continue
            if info["origin"] is None:
                info["origin"] = (fix.latitude, fix.longitude, fix.altitude)
            t_ns = fix.stamp if stamp == "header" else message.log_time
            if fmt == "lla":
                poses.append((t_ns / 1e9, fix.latitude, fix.longitude, fix.altitude, fix.status))
                continue
            poses.append((t_ns / 1e9, *to_enu(fix.latitude, fix.longitude, fix.altitude, info["origin"]), 0.0, 0.0, 0.0, 1.0))
        else:
            raise RuntimeError(f"{topic}: unsupported message type {message.type!r}")
        if fmt == "lla" and message.type != FIX_TYPE:
            raise RuntimeError("--format lla needs a NavSatFix topic")
    if info["type"] is None:
        raise RuntimeError(f"topic {topic} not found in {bag}")
    poses.sort(key=lambda p: p[0])
    return poses, info


def write_lla(path: Path, fixes: list[tuple[float, ...]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        handle.write("# timestamp lat lon alt status\n")
        for t, lat, lon, alt, status in fixes:
            handle.write(f"{t:.9f} {lat:.10f} {lon:.10f} {alt:.4f} {status}\n")


def write_tum(path: Path, poses: list[tuple[float, ...]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        for t, x, y, z, qx, qy, qz, qw in poses:
            handle.write(f"{t:.9f} {x:.6f} {y:.6f} {z:.6f} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}\n")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Extract a pose or GNSS topic from a ROS 2 bag into TUM format.")
    parser.add_argument("bag", type=Path, help="Bag directory, .db3 or .mcap file.")
    parser.add_argument("--topic", required=True, help="Topic to extract.")
    parser.add_argument("--out", type=Path, required=True, help="Output TUM file.")
    parser.add_argument("--stamp", choices=["header", "log"], default="header",
                        help="Use the message header stamp (default) or the bag storage time.")
    parser.add_argument("--origin", type=float, nargs=3, metavar=("LAT", "LON", "ALT"),
                        help="ENU origin for NavSatFix topics (default: first valid fix).")
    parser.add_argument("--min-status", type=int, default=0,
                        help="Drop NavSatFix messages with status below this (default 0 = any fix).")
    parser.add_argument("--geo", choices=["ellipsoid", "sphere"], default="ellipsoid",
                        help="NavSatFix to ENU model: exact WGS84 (default) or the Rig 3D sim's sphere.")
    parser.add_argument("--format", dest="fmt", choices=["tum", "lla"], default="tum",
                        help="Output TUM poses (default) or raw 'timestamp lat lon alt status' fixes.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        poses, info = extract(args.bag, args.topic, args.stamp, tuple(args.origin) if args.origin else None,
                              args.min_status, args.geo, args.fmt)
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    (write_lla if args.fmt == "lla" else write_tum)(args.out, poses)
    print(f"{args.topic} ({info['type']}): wrote {len(poses)} {'fixes' if args.fmt == 'lla' else 'poses'} to {args.out}")
    if info["type"] == FIX_TYPE and args.fmt == "tum":
        print(f"ENU origin: {info['origin']}  skipped without fix: {info['skipped_no_fix']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
