#!/usr/bin/env python3
"""Export a map localization run for the web viewer (site/map.html).

Writes <out>.bin (map points as little-endian uint16 x y z, quantized over the
bounds in the JSON) and <out>.json (bounds, decimated trajectories, GNSS fixes,
per scan match quality, checkpoints with errors). All positions are ENU metres
around the map origin.

Usage:
  python3 scripts/export_map_view.py --map maps/generated/cs1.pcd \
    --localized run/localized --checkpoints $E/ground_truth/construction_seq2.csv \
    --eval run/localized/eval/checkpoints.csv --map-poses cs1/fused/fused.tum \
    --fixes cs2/gnss_fix.lla --compare "GNSS + LIO fusion=cs2/fused/eval/checkpoints.csv" \
    --title "..." --out site/assets/map/cs2_on_cs1

Needs numpy.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import geodesy  # noqa: E402
from eval_checkpoints import read_checkpoints  # noqa: E402
from pcd_map import read_map_meta, read_pcd, voxel_downsample  # noqa: E402


def r(v, nd=2):
    return [round(float(x), nd) for x in v]


def decimate(times, rate):
    keep, last = [], -1e9
    for i, t in enumerate(times):
        if t - last >= 1.0 / rate - 1e-6:
            keep.append(i)
            last = t
    return keep


def read_eval(path: Path) -> dict[str, dict]:
    with path.open(newline="") as f:
        return {row["point_id"]: row for row in csv.DictReader(f)}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", type=Path, required=True)
    ap.add_argument("--localized", type=Path, required=True, help="localize_on_map.py output directory")
    ap.add_argument("--checkpoints", type=Path, required=True, help="Ground truth checkpoint CSV (UTM)")
    ap.add_argument("--eval", type=Path, required=True, help="eval_checkpoints.py checkpoints.csv of the localized run")
    ap.add_argument("--map-poses", type=Path, help="Trajectory the map was built from (map frame)")
    ap.add_argument("--fixes", type=Path, help=".lla GNSS fixes of the localized run")
    ap.add_argument("--compare", action="append", default=[], metavar="NAME=CSV",
                    help="Other methods' eval checkpoints.csv for the same run")
    ap.add_argument("--utm-zone", type=int, default=32)
    ap.add_argument("--height-offset", type=float, default=48.22)
    ap.add_argument("--voxel", type=float, default=0.25)
    ap.add_argument("--rate", type=float, default=5.0, help="Trajectory samples per second")
    ap.add_argument("--title", default="")
    ap.add_argument("--out", type=Path, required=True, help="Output path without extension")
    args = ap.parse_args()

    meta = read_map_meta(args.map)
    origin = tuple(meta["origin_lla"])
    pts = voxel_downsample(read_pcd(args.map), args.voxel)
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    q = np.round((pts - lo) / (hi - lo) * 65535).astype("<u2")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.with_suffix(".bin").write_bytes(q.tobytes())

    rows = np.loadtxt(args.localized / "localized.tum", comments="#", ndmin=2)
    t0 = float(rows[0, 0])
    with (args.localized / "scans.csv").open(newline="") as f:
        quality = {round(float(row["t"]), 3): row for row in csv.DictReader(f)}
    keep = decimate(rows[:, 0], args.rate)
    traj = {"t": [], "p": [], "inl": [], "acc": []}
    for i in keep:
        t = float(rows[i, 0])
        qrow = quality.get(round(t, 3), {})
        traj["t"].append(round(t - t0, 2))
        traj["p"].append(r(rows[i, 1:4]))
        traj["inl"].append(round(float(qrow["inlier_ratio"]), 2) if qrow.get("inlier_ratio") else None)
        traj["acc"].append(int(qrow.get("accepted", 0) or 0))

    view = {"title": args.title, "origin_lla": list(origin), "voxel_m": args.voxel, "count": int(len(pts)),
            "bounds": {"min": r(lo, 3), "max": r(hi, 3)}, "points": args.out.with_suffix(".bin").name,
            "duration_s": round(float(rows[-1, 0]) - t0, 1), "traj": traj}

    if args.map_poses:
        mp = np.loadtxt(args.map_poses, comments="#", ndmin=2)
        view["map_path"] = [r(mp[i, 1:4]) for i in decimate(mp[:, 0], 1.0)]

    if args.fixes:
        fixes = []
        last = -1e9
        for line in open(args.fixes):
            if not line.strip() or line.startswith("#"):
                continue
            t, lat, lon, alt, st = (float(v) for v in line.split()[:5])
            if t - last < 1.0 or t < t0:
                continue
            last = t
            fixes.append([round(t - t0, 1), *r(geodesy.lla_to_enu(lat, lon, alt, origin))])
        view["fixes"] = fixes

    ev = read_eval(args.eval)
    comps = {}
    for item in args.compare:
        name, _, path = item.partition("=")
        comps[name] = read_eval(Path(path))
    cps = []
    for cp in read_checkpoints(args.checkpoints):
        e, n, h = cp["p"]
        lat, lon = geodesy.utm_to_lla(e, n, args.utm_zone)
        enu = geodesy.lla_to_enu(lat, lon, h + args.height_offset, origin)
        row = ev.get(cp["id"])
        item = {"id": cp["id"], "env": cp["env"], "t": round(cp["t"] - t0, 1), "p": r(enu)}
        if row:
            item["err"] = round(float(row["error_3d_m"]), 3)
            item["err_h"] = round(float(row["error_horizontal_m"]), 3)
            item["d"] = r((row["de_m"], row["dn_m"], row["du_m"]), 3)
        item["compare"] = {name: round(float(c[cp["id"]]["error_3d_m"]), 3) for name, c in comps.items() if cp["id"] in c}
        cps.append(item)
    view["checkpoints"] = cps

    def rmse(vals):
        vals = [v for v in vals if v is not None]
        return round(math.sqrt(sum(v * v for v in vals) / len(vals)), 3) if vals else None

    view["summary"] = {"map localization": rmse([c.get("err") for c in cps]),
                       **{name: rmse([c["compare"].get(name) for c in cps]) for name in comps}}
    loc = json.loads((args.localized / "localized.json").read_text())
    view["run"] = {"matches_used": loc.get("matches_used"), "matches_rejected": loc.get("matches_rejected"),
                   "init": loc.get("init"), "runtime_s": loc.get("runtime_s")}
    args.out.with_suffix(".json").write_text(json.dumps(view, separators=(",", ":")) + "\n")
    print(f"{args.out}.bin: {len(pts)} points ({len(pts) * 6 / 1e6:.1f} MB); {args.out}.json: "
          f"{len(traj['t'])} poses, {len(cps)} checkpoints, summary {view['summary']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
