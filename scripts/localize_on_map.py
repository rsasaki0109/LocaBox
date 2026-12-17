#!/usr/bin/env python3
"""Localize odometry + scans against a prior point cloud map (no GNSS after start).

For each scan, the odometry predicts the body pose in the map
(T_map_body = T_map_odom * T_odom_body). Point-to-plane ICP against the map
corrects it, and the correction updates T_map_odom. A scan whose match is
weak (few inliers, or a jump larger than the gates) is not used, and the
odometry carries the pose. Causal: each output uses only earlier data.

Start pose: --init-pose X Y Z YAW_DEG in the map frame, or --init-fixes (an
.lla file): the first fix gives the position and a yaw search finds the
heading. After that no GNSS is used.

Usage:
  python3 scripts/localize_on_map.py <bag with scans> --odom trajectory.tum --map map.pcd \
      --init-fixes gnss_fix.lla --out run/localized

Writes <out>/localized.tum (body pose, ENU around the map origin),
<out>/scans.csv (per scan match quality) and <out>/localized.json. Needs numpy
and scipy.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from geodesy import lla_to_enu  # noqa: E402
from pcd_map import (iter_scans, matrix_to_quat, pose_matrix, range_filter, read_map_meta, read_pcd,  # noqa: E402
                     rot_z, transform, voxel_downsample)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp_so3(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + skew(w)
    k = skew(w / th)
    return np.eye(3) + math.sin(th) * k + (1 - math.cos(th)) * k @ k


class PlaneMap:
    """Map points with local plane normals; only planar neighbourhoods are kept."""

    def __init__(self, pts: np.ndarray, voxel: float = 0.2, k: int = 10, max_curvature: float = 0.05):
        pts = voxel_downsample(pts, voxel)
        tree = cKDTree(pts)
        normals = np.zeros_like(pts)
        curv = np.ones(len(pts))
        for s in range(0, len(pts), 200_000):
            q = pts[s:s + 200_000]
            _, idx = tree.query(q, k=k, workers=-1)
            nb = pts[idx]
            nb = nb - nb.mean(axis=1, keepdims=True)
            cov = np.einsum("nki,nkj->nij", nb, nb) / k
            w, v = np.linalg.eigh(cov)
            normals[s:s + len(q)] = v[:, :, 0]
            curv[s:s + len(q)] = w[:, 0] / np.maximum(w.sum(axis=1), 1e-12)
        keep = curv < max_curvature
        self.points, self.normals = pts[keep], normals[keep]
        self.tree = cKDTree(self.points)
        self.total = len(pts)


def icp(pmap: PlaneMap, src: np.ndarray, t0: np.ndarray, max_corr: float, iters: int, huber: float = 0.1,
        damping: float = 1e-3):
    """Point-to-plane ICP. Returns (T, inlier_ratio, rmse, n_matched)."""
    t = t0.copy()
    for _ in range(iters):
        q = transform(t, src)
        d, idx = pmap.tree.query(q, distance_upper_bound=max_corr, workers=-1)
        ok = np.isfinite(d)
        if ok.sum() < 30:
            return t, 0.0, float("inf"), int(ok.sum())
        qv, m, n = q[ok], pmap.points[idx[ok]], pmap.normals[idx[ok]]
        c = qv.mean(axis=0)
        r = np.einsum("ij,ij->i", n, qv - m)
        w = np.where(np.abs(r) <= huber, 1.0, huber / np.abs(r))
        j = np.hstack([np.cross(qv - c, n), n])
        h = (j * w[:, None]).T @ j + damping * len(r) * np.eye(6)
        g = (j * w[:, None]).T @ r
        dx = -np.linalg.solve(h, g)
        dr = exp_so3(dx[:3])
        step = np.eye(4)
        step[:3, :3] = dr
        step[:3, 3] = c - dr @ c + dx[3:]
        t = step @ t
        if np.linalg.norm(dx[:3]) < 1e-4 and np.linalg.norm(dx[3:]) < 1e-3:
            break
    q = transform(t, src)
    d, idx = pmap.tree.query(q, distance_upper_bound=max_corr, workers=-1)
    ok = np.isfinite(d)
    if ok.sum() == 0:
        return t, 0.0, float("inf"), 0
    r = np.abs(np.einsum("ij,ij->i", pmap.normals[idx[ok]], q[ok] - pmap.points[idx[ok]]))
    inl = r < 0.2
    rmse = float(np.sqrt(np.mean(r[inl] ** 2))) if inl.any() else float("inf")
    return t, float(inl.sum() / len(src)), rmse, int(ok.sum())


def prepare(pts: np.ndarray, voxel: float, min_range: float, max_range: float, max_points: int) -> np.ndarray:
    pts = voxel_downsample(range_filter(pts, min_range, max_range), voxel)
    if len(pts) > max_points:
        pts = pts[np.linspace(0, len(pts) - 1, max_points).astype(int)]
    return pts


def rotation_angle(r: np.ndarray) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2))))


def load_tum(path: Path):
    rows = np.loadtxt(path, comments="#", ndmin=2)
    return rows[:, 0], rows[:, 1:8]


def first_fix(path: Path, after: float, min_status: int):
    for line in open(path):
        if not line.strip() or line.startswith("#"):
            continue
        t, lat, lon, alt, st = (float(v) for v in line.split()[:5])
        if t >= after and st >= min_status:
            return t, (lat, lon, alt)
    raise RuntimeError(f"no fix after {after} in {path}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--odom", type=Path, required=True, help="Odometry TUM (body frame, same stamps as the scans).")
    ap.add_argument("--map", type=Path, required=True, help="PCD map; origin read from <map>.json.")
    ap.add_argument("--origin", type=float, nargs=3, metavar=("LAT", "LON", "ALT"),
                    help="Map ENU origin, if <map>.json does not give it.")
    ap.add_argument("--topic", default="/cloud_registered_body")
    ap.add_argument("--out", type=Path, required=True)
    init = ap.add_mutually_exclusive_group(required=True)
    init.add_argument("--init-pose", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW_DEG"))
    init.add_argument("--init-fixes", type=Path, help=".lla fixes; only the first one is used.")
    ap.add_argument("--init-min-status", type=int, default=0)
    ap.add_argument("--init-scans", type=int, default=10, help="Scans merged (via odometry) for the start search.")
    ap.add_argument("--yaw-step", type=float, default=10.0)
    ap.add_argument("--scan-voxel", type=float, default=0.5)
    ap.add_argument("--max-points", type=int, default=1500)
    ap.add_argument("--min-range", type=float, default=1.0)
    ap.add_argument("--max-range", type=float, default=60.0)
    ap.add_argument("--max-corr", type=float, default=1.0)
    ap.add_argument("--iters", type=int, default=10)
    ap.add_argument("--min-inliers", type=float, default=0.4, help="Inlier ratio needed to use a match.")
    ap.add_argument("--max-jump", type=float, default=0.5, help="Largest accepted correction [m].")
    ap.add_argument("--max-jump-deg", type=float, default=3.0)
    ap.add_argument("--every", type=int, default=1, help="Match every n-th scan; the odometry carries the rest.")
    args = ap.parse_args()

    meta = read_map_meta(args.map)
    origin = tuple(args.origin) if args.origin else tuple(meta.get("origin_lla", ()))
    if len(origin) != 3:
        raise SystemExit("map origin unknown: pass --origin or keep <map>.json next to the map")
    wall = time.time()
    pmap = PlaneMap(read_pcd(args.map))
    print(f"map: {pmap.total} points at 0.2 m, {len(pmap.points)} planar ({time.time() - wall:.1f} s)")

    otimes, ostates = load_tum(args.odom)

    def odom_at(t):
        i = int(np.searchsorted(otimes, t))
        cand = [j for j in (i - 1, i) if 0 <= j < len(otimes)]
        j = min(cand, key=lambda j: abs(otimes[j] - t))
        return pose_matrix(ostates[j, :3], ostates[j, 3:]) if abs(otimes[j] - t) < 0.01 else None

    args.out.mkdir(parents=True, exist_ok=True)
    rows, out = [], []
    t_mo = None
    init_buf, init_info = [], {}
    used = rejected = 0
    for k, (t, raw) in enumerate(iter_scans(args.bag, args.topic)):
        t_ob = odom_at(t)
        if t_ob is None:
            continue
        if t_mo is None:
            if args.init_fixes:
                tf, lla = first_fix(args.init_fixes, t, args.init_min_status)
                if not init_buf and tf - t > 1.0:
                    continue  # wait until fixes start
            init_buf.append((t, t_ob, raw))
            if len(init_buf) < args.init_scans:
                continue
            t_ob0 = init_buf[0][1]
            merged = np.concatenate([transform(np.linalg.inv(t_ob0) @ tb, range_filter(p, args.min_range, args.max_range))
                                     for _, tb, p in init_buf])
            src = prepare(merged, args.scan_voxel, 0.0, 1e9, 4 * args.max_points)
            if args.init_pose:
                x, y, z, yaw = args.init_pose
                pos, yaws = np.array([x, y, z]), [math.radians(yaw)]
            else:
                pos = np.array(lla_to_enu(*lla, origin))
                yaws = np.radians(np.arange(0.0, 360.0, args.yaw_step))
            best = None
            for yaw in yaws:
                t0 = np.eye(4)
                t0[:3, :3] = rot_z(yaw)
                t0[:3, 3] = pos
                for corr in (3.0, 1.5, 0.75):
                    t0, ratio, rmse, _ = icp(pmap, src, t0, corr, 15)
                if best is None or ratio > best[1]:
                    best = (t0, ratio, rmse, yaw)
            t_mb0, ratio, rmse, yaw = best
            t_mo = t_mb0 @ np.linalg.inv(t_ob0)
            init_info = {"time": round(init_buf[0][0], 3), "start_position": [round(float(v), 3) for v in pos],
                         "yaw_guess_deg": round(math.degrees(yaw), 1), "inlier_ratio": round(ratio, 3),
                         "rmse_m": round(rmse, 4),
                         "offset_from_start_position_m": round(float(np.linalg.norm(t_mb0[:3, 3] - pos)), 3)}
            print(f"start: yaw guess {math.degrees(yaw):.0f} deg, inlier ratio {ratio:.2f}, rmse {rmse:.3f} m, "
                  f"moved {init_info['offset_from_start_position_m']} m from the start position")
            for tb_t, tb, _ in init_buf:  # the buffered scans get odometry-only poses
                out.append((tb_t, t_mo @ tb))
                rows.append((f"{tb_t:.6f}", 0, "", "", "", ""))
            continue

        pred = t_mo @ t_ob
        accepted, ratio, rmse, jump, jump_deg = False, 0.0, float("nan"), 0.0, 0.0
        if k % args.every == 0:
            src = prepare(raw, args.scan_voxel, args.min_range, args.max_range, args.max_points)
            est, ratio, rmse, _ = icp(pmap, src, pred, args.max_corr, args.iters)
            delta = est @ np.linalg.inv(pred)
            jump, jump_deg = float(np.linalg.norm(est[:3, 3] - pred[:3, 3])), rotation_angle(delta[:3, :3])
            accepted = ratio >= args.min_inliers and jump <= args.max_jump and jump_deg <= args.max_jump_deg
            if accepted:
                t_mo = est @ np.linalg.inv(t_ob)
                pred = est
                used += 1
            else:
                rejected += 1
        out.append((t, pred))
        rows.append((f"{t:.6f}", int(accepted), f"{ratio:.3f}", f"{rmse:.4f}", f"{jump:.3f}", f"{jump_deg:.3f}"))

    if t_mo is None:
        raise SystemExit("never initialized: no scans with odometry (and fixes)")
    with open(args.out / "localized.tum", "w") as f:
        f.write("# timestamp x y z qx qy qz qw (body in map ENU)\n")
        for t, m in out:
            q = matrix_to_quat(m[:3, :3])
            f.write(f"{t:.9f} {m[0, 3]:.6f} {m[1, 3]:.6f} {m[2, 3]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")
    with open(args.out / "scans.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "accepted", "inlier_ratio", "rmse_m", "correction_m", "correction_deg"])
        w.writerows(rows)
    summary = {"map": str(args.map), "origin_lla": list(origin), "odom": str(args.odom), "bag": str(args.bag),
               "poses_out": len(out), "matches_used": used, "matches_rejected": rejected, "init": init_info,
               "runtime_s": round(time.time() - wall, 1),
               "params": {k: v for k, v in vars(args).items() if k not in ("bag", "odom", "map", "out", "init_fixes")}}
    (args.out / "localized.json").write_text(json.dumps(summary, indent=2, default=str) + "\n")
    print(f"{args.out / 'localized.tum'}: {len(out)} poses, {used} matches used, {rejected} rejected, "
          f"{summary['runtime_s']} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
