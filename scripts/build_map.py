#!/usr/bin/env python3
"""Build a georeferenced point cloud map from body-frame scans and poses.

Each scan (e.g. FAST-LIO /cloud_registered_body: deskewed, IMU frame, stamped
like /Odometry) is placed with the pose of the same stamp from a TUM file (e.g.
the fused trajectory, ENU around --origin) and the result is voxel downsampled.

Usage:
  python3 scripts/build_map.py <bag> --poses fused.tum --origin LAT LON ALT --out map.pcd

Writes <out> (binary PCD, x y z float32, ENU metres around the origin) and
<out>.json (origin, voxel size, inputs). Needs numpy.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pcd_map import iter_scans, pose_matrix, range_filter, transform, voxel_downsample, write_pcd  # noqa: E402


def load_tum(path: Path) -> tuple[np.ndarray, np.ndarray]:
    rows = np.loadtxt(path, comments="#", ndmin=2)
    return rows[:, 0], rows[:, 1:8]


def build(bag: Path, poses: Path, topic: str, voxel: float, min_range: float, max_range: float,
          every: int, tol: float) -> tuple[np.ndarray, dict]:
    times, states = load_tum(poses)
    chunks, pending, used, skipped = [], [], 0, 0
    for k, (t, pts) in enumerate(iter_scans(bag, topic)):
        if k % every:
            continue
        i = int(np.searchsorted(times, t))
        cand = [j for j in (i - 1, i) if 0 <= j < len(times)]
        j = min(cand, key=lambda j: abs(times[j] - t)) if cand else None
        if j is None or abs(times[j] - t) > tol:
            skipped += 1
            continue
        pts = range_filter(pts, min_range, max_range)
        pending.append(transform(pose_matrix(states[j, :3], states[j, 3:]), voxel_downsample(pts, voxel)))
        used += 1
        if len(pending) >= 50:
            chunks.append(voxel_downsample(np.concatenate(pending), voxel))
            pending = []
        if len(chunks) >= 20:
            chunks = [voxel_downsample(np.concatenate(chunks), voxel)]
    if pending:
        chunks.append(np.concatenate(pending))
    if not chunks:
        raise RuntimeError("no scan matched a pose: check --topic, --poses and --tol")
    cloud = voxel_downsample(np.concatenate(chunks), voxel)
    info = {"scans_used": used, "scans_without_pose": skipped, "points": int(len(cloud)),
            "bounds_min": [round(float(v), 3) for v in cloud.min(axis=0)],
            "bounds_max": [round(float(v), 3) for v in cloud.max(axis=0)]}
    return cloud, info


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--poses", type=Path, required=True, help="TUM poses of the scan frame (same stamps as the scans).")
    ap.add_argument("--origin", type=float, nargs=3, required=True, metavar=("LAT", "LON", "ALT"),
                    help="ENU origin of --poses; stored in the map metadata.")
    ap.add_argument("--topic", default="/cloud_registered_body")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--voxel", type=float, default=0.1)
    ap.add_argument("--min-range", type=float, default=1.0, help="Drop points closer than this (the rig and its carrier).")
    ap.add_argument("--max-range", type=float, default=60.0)
    ap.add_argument("--every", type=int, default=1, help="Use every n-th scan.")
    ap.add_argument("--tol", type=float, default=0.01, help="Max scan-to-pose stamp difference [s].")
    args = ap.parse_args()

    cloud, info = build(args.bag, args.poses, args.topic, args.voxel, args.min_range, args.max_range, args.every, args.tol)
    write_pcd(args.out, cloud)
    meta = {"frame": "ENU", "origin_lla": args.origin, "voxel_m": args.voxel, "bag": str(args.bag),
            "topic": args.topic, "poses": str(args.poses), "min_range_m": args.min_range,
            "max_range_m": args.max_range, "every": args.every, **info}
    args.out.with_suffix(".json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"{args.out}: {info['points']} points from {info['scans_used']} scans "
          f"({info['scans_without_pose']} without pose)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
