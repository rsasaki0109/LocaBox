#!/usr/bin/env python3
"""Evaluate a trajectory against surveyed checkpoints in UTM.

Some datasets have no continuous ground-truth trajectory. Instead, the rig was
placed on surveyed points at known times. This script looks up the estimate at
each checkpoint time and reports the absolute error, without alignment, plus an
SE3-aligned error for comparison.

Checkpoint CSV header: point_id,easting,northing,height[,env],timestamp

Estimate formats:
- tum: `timestamp x y z qx qy qz qw` in a local WGS84 ENU frame; give --origin
- lla: `timestamp lat lon alt [status ...]` (bag_to_tum.py --format lla, or a
  receiver log with the same columns)

Heights: estimate heights are ellipsoidal. --height-offset is subtracted to reach
the checkpoint height system (for example the geoid undulation).
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
from pathlib import Path
from typing import Any

import geodesy
from eval_trajectory import align, qrot, stats


def read_checkpoints(path: Path) -> list[dict[str, Any]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return [{
            "id": row["point_id"],
            "env": row.get("env") or "-",
            "t": float(row["timestamp"]),
            "p": (float(row["easting"]), float(row["northing"]), float(row["height"])),
        } for row in csv.DictReader(handle)]


def read_estimate(path: Path, fmt: str, origin, zone: int, height_offset: float, lever) -> list[tuple]:
    """Return sorted (t, easting, northing, height, status) at the checkpoint reference point."""
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if not parts or parts[0].startswith("#"):
            continue
        t = float(parts[0])
        if fmt == "tum":
            pos = tuple(float(v) for v in parts[1:4])
            q = tuple(float(v) for v in parts[4:8])
            dx, dy, dz = qrot(q, lever)
            lat, lon, h = geodesy.enu_to_lla(pos[0] + dx, pos[1] + dy, pos[2] + dz, origin)
            status = None
        else:
            lat, lon, h = (float(v) for v in parts[1:4])
            status = int(float(parts[4])) if len(parts) > 4 else None
            if any(lever):
                ref = (lat, lon, h)
                lat, lon, h = geodesy.enu_to_lla(*lever, ref)
        if any(math.isnan(v) for v in (lat, lon, h)):
            continue
        e, n = geodesy.lla_to_utm(lat, lon, zone)
        out.append((t, e, n, h - height_offset, status))
    out.sort(key=lambda r: r[0])
    return out


def lookup(est: list[tuple], times: list[float], t: float, max_dt: float, interp_gap: float):
    """Estimate at time t: linear interpolation across gaps <= interp_gap, else nearest within max_dt."""
    i = bisect.bisect_left(times, t)
    if 0 < i < len(times):
        a, b = est[i - 1], est[i]
        if b[0] - a[0] <= interp_gap:
            w = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
            near = a if t - a[0] <= b[0] - t else b
            return tuple(a[k] + w * (b[k] - a[k]) for k in (1, 2, 3)), min(t - a[0], b[0] - t), near[4]
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(est) and (best is None or abs(est[j][0] - t) < abs(est[best][0] - t)):
            best = j
    if best is None or abs(est[best][0] - t) > max_dt:
        return None
    return est[best][1:4], abs(est[best][0] - t), est[best][4]


def anchor_transform(est_ant: list[tuple], fixes: list[tuple], until_s: float | None, max_dt: float, interp_gap: float):
    """SE3 fit of the estimate's antenna track onto GNSS fixes (UTM), using fixes up to until_s after the first one."""
    times = [r[0] for r in est_ant]
    pairs = []
    t0 = fixes[0][0] if fixes else 0.0
    for f in fixes:
        if until_s is not None and f[0] - t0 > until_s:
            break
        hit = lookup(est_ant, times, f[0], max_dt, interp_gap)
        if hit:
            pairs.append((hit[0], f[1:4]))
    if len(pairs) < 3:
        raise SystemExit(f"anchor: only {len(pairs)} fixes overlap the estimate")
    c = pairs[0][1]
    est_l = [tuple(e[k] - c[k] for k in range(3)) for e, _ in pairs]
    ref_l = [tuple(r[k] - c[k] for k in range(3)) for _, r in pairs]
    q, tr = align(est_l, ref_l, "se3")
    resid = []
    for e, r in zip(est_l, ref_l):
        m = qrot(q, e)
        resid.append(math.sqrt(sum((m[k] + tr[k] - r[k]) ** 2 for k in range(3))))
    info = {"fixes_used": len(pairs), "residual": stats(resid),
            "extent_m": max(math.hypot(r[0] - c[0], r[1] - c[1]) for _, r in pairs),
            "yaw_deg": math.degrees(2 * math.atan2(q[2], q[3]))}
    return (q, tr, c), info


def apply_transform(est: list[tuple], transform) -> list[tuple]:
    q, tr, c = transform
    out = []
    for t, e, n, h, status in est:
        m = qrot(q, (e - c[0], n - c[1], h - c[2]))
        out.append((t, m[0] + tr[0] + c[0], m[1] + tr[1] + c[1], m[2] + tr[2] + c[2], status))
    return out


def evaluate(est: list[tuple], checkpoints: list[dict[str, Any]], max_dt: float = 2.0, interp_gap: float = 2.5,
             min_status: int | None = None) -> dict[str, Any]:
    if min_status is not None:
        est = [r for r in est if r[4] is None or r[4] >= min_status]
    times = [r[0] for r in est]
    rows, missed = [], []
    for cp in checkpoints:
        hit = lookup(est, times, cp["t"], max_dt, interp_gap) if est else None
        if hit is None:
            missed.append(cp["id"])
            continue
        p, dt, status = hit
        d = tuple(p[k] - cp["p"][k] for k in range(3))
        rows.append({"id": cp["id"], "env": cp["env"], "t": cp["t"], "dt": dt, "status": status, "est": p,
                     "ref": cp["p"], "de": d[0], "dn": d[1], "du": d[2],
                     "err_h": math.hypot(d[0], d[1]), "err_3d": math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)})
    result: dict[str, Any] = {
        "checkpoints": len(checkpoints),
        "matched": len(rows),
        "missed": missed,
        "error_3d": stats([r["err_3d"] for r in rows]),
        "error_horizontal": stats([r["err_h"] for r in rows]),
        "error_vertical": stats([abs(r["du"]) for r in rows]),
        "vertical_bias_m": sum(r["du"] for r in rows) / len(rows) if rows else None,
        "by_env": {},
        "rows": rows,
    }
    for env in sorted({r["env"] for r in rows}):
        sel = [r for r in rows if r["env"] == env]
        result["by_env"][env] = {"n": len(sel), "rmse_3d": stats([r["err_3d"] for r in sel])["rmse"],
                                 "rmse_horizontal": stats([r["err_h"] for r in sel])["rmse"]}
    statuses = {r["status"] for r in rows if r["status"] is not None}
    if statuses:
        result["by_status"] = {}
        for st in sorted(statuses):
            sel = [r for r in rows if r["status"] == st]
            result["by_status"][str(st)] = {"n": len(sel), "rmse_3d": stats([r["err_3d"] for r in sel])["rmse"],
                                            "rmse_horizontal": stats([r["err_h"] for r in sel])["rmse"]}
    if len(rows) >= 3:
        # align in a local frame to keep the eigen solve well conditioned
        c = rows[0]["ref"]
        est_l = [tuple(r["est"][k] - c[k] for k in range(3)) for r in rows]
        ref_l = [tuple(r["ref"][k] - c[k] for k in range(3)) for r in rows]
        q, tr = align(est_l, ref_l, "se3")
        errs = []
        for e, r in zip(est_l, ref_l):
            m = qrot(q, e)
            errs.append(math.sqrt(sum((m[k] + tr[k] - r[k]) ** 2 for k in range(3))))
        result["error_3d_se3_aligned"] = stats(errs)
    return result


def write_outputs(out: Path, result: dict[str, Any], name: str, args: argparse.Namespace) -> None:
    out.mkdir(parents=True, exist_ok=True)
    rows = result.pop("rows")
    with (out / "checkpoints.csv").open("w", newline="", encoding="utf-8") as handle:
        w = csv.writer(handle)
        w.writerow(["point_id", "env", "timestamp", "dt_s", "status", "de_m", "dn_m", "du_m", "error_horizontal_m", "error_3d_m"])
        for r in rows:
            w.writerow([r["id"], r["env"], f"{r['t']:.6f}", f"{r['dt']:.3f}", "" if r["status"] is None else r["status"],
                        f"{r['de']:.4f}", f"{r['dn']:.4f}", f"{r['du']:.4f}", f"{r['err_h']:.4f}", f"{r['err_3d']:.4f}"])
    meta = {"name": name, "estimate": str(args.estimate), "checkpoints_file": str(args.checkpoints),
            "format": args.format, "origin": args.origin, "utm_zone": args.utm_zone,
            "height_offset_m": args.height_offset, "lever_m": args.lever, "max_dt_s": args.max_dt,
            "interp_gap_s": args.interp_gap, "min_status": args.min_status}
    (out / "metrics.json").write_text(json.dumps({**meta, **result}, indent=2) + "\n", encoding="utf-8")

    def f(v):
        return "-" if v is None else f"{v:.3f} m"
    lines = [f"# Checkpoint evaluation: {name}", "",
             f"- estimate: `{args.estimate}` ({args.format})",
             f"- checkpoints: `{args.checkpoints}`: {result['matched']} of {result['checkpoints']} matched"
             + (f", missed {', '.join(result['missed'])}" if result["missed"] else ""),
             f"- UTM zone {args.utm_zone}, height offset {args.height_offset} m, lever {args.lever}", "",
             "| Error | RMSE | median | max |", "| --- | --- | --- | --- |"]
    for label, key in (("3D", "error_3d"), ("horizontal", "error_horizontal"), ("vertical", "error_vertical"),
                       ("3D after SE3 alignment", "error_3d_se3_aligned")):
        s = result.get(key)
        if s:
            lines.append(f"| {label} | {f(s['rmse'])} | {f(s['median'])} | {f(s['max'])} |")
    lines += ["", f"Vertical bias (estimate minus checkpoint): {f(result['vertical_bias_m'])}", "",
              "| env | n | RMSE 3D | RMSE horizontal |", "| --- | --- | --- | --- |"]
    for env, s in result["by_env"].items():
        lines.append(f"| {env} | {s['n']} | {f(s['rmse_3d'])} | {f(s['rmse_horizontal'])} |")
    if result.get("by_status"):
        lines += ["", "| fix status | n | RMSE 3D | RMSE horizontal |", "| --- | --- | --- | --- |"]
        for st, s in result["by_status"].items():
            lines.append(f"| {st} | {s['n']} | {f(s['rmse_3d'])} | {f(s['rmse_horizontal'])} |")
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    result["rows"] = rows


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Evaluate a trajectory against surveyed UTM checkpoints.")
    p.add_argument("estimate", type=Path)
    p.add_argument("checkpoints", type=Path, help="CSV: point_id,easting,northing,height[,env],timestamp")
    p.add_argument("--format", choices=["tum", "lla"], default="tum")
    p.add_argument("--origin", type=float, nargs=3, metavar=("LAT", "LON", "ALT"), help="ENU origin of a TUM estimate.")
    p.add_argument("--utm-zone", type=int, required=True)
    p.add_argument("--height-offset", type=float, default=0.0,
                   help="Subtracted from ellipsoidal heights, e.g. the geoid undulation (m).")
    p.add_argument("--lever", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                   help="Offset from the estimate point to the checkpoint reference point: body frame for tum, ENU for lla.")
    p.add_argument("--max-dt", type=float, default=2.0, help="Nearest-pose tolerance when not interpolating (s).")
    p.add_argument("--interp-gap", type=float, default=2.5, help="Interpolate across estimate gaps up to this (s).")
    p.add_argument("--min-status", type=int, help="lla only: ignore fixes with status below this.")
    p.add_argument("--anchor", type=Path,
                   help="lla GNSS file: rigidly align a tum estimate to these fixes before evaluation "
                        "(GNSS initialization of an odometry frame).")
    p.add_argument("--anchor-lever", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                   help="Body-frame offset from the estimate point to the GNSS antenna.")
    p.add_argument("--anchor-until", type=float, help="Use only fixes in the first N seconds of the anchor file.")
    p.add_argument("--anchor-min-status", type=int, default=0, help="Ignore anchor fixes below this status.")
    p.add_argument("--name", default="checkpoints")
    p.add_argument("--out", type=Path)
    return p.parse_args()


def main() -> int:
    args = parse_args()
    if args.format == "tum" and not args.origin:
        raise SystemExit("--origin is required for a TUM estimate")
    est = read_estimate(args.estimate, args.format, tuple(args.origin) if args.origin else None,
                        args.utm_zone, args.height_offset, tuple(args.lever))
    anchor_info = None
    if args.anchor:
        if args.format != "tum":
            raise SystemExit("--anchor needs a tum estimate")
        est_ant = read_estimate(args.estimate, "tum", tuple(args.origin), args.utm_zone, args.height_offset,
                                tuple(args.anchor_lever))
        fixes = [f for f in read_estimate(args.anchor, "lla", None, args.utm_zone, args.height_offset, (0.0, 0.0, 0.0))
                 if f[4] is None or f[4] >= args.anchor_min_status]
        transform, anchor_info = anchor_transform(est_ant, fixes, args.anchor_until, args.max_dt, args.interp_gap)
        est = apply_transform(est, transform)
    result = evaluate(est, read_checkpoints(args.checkpoints), args.max_dt, args.interp_gap, args.min_status)
    if anchor_info:
        result["anchor"] = {"file": str(args.anchor), "until_s": args.anchor_until, **anchor_info}
        print(f"  anchored on {anchor_info['fixes_used']} fixes within {anchor_info['extent_m']:.1f} m of the first, "
              f"residual RMSE {anchor_info['residual']['rmse']:.3f} m, yaw {anchor_info['yaw_deg']:.1f} deg")
    s3, sh, sa = result["error_3d"], result["error_horizontal"], result.get("error_3d_se3_aligned")
    print(f"{args.name}: matched {result['matched']}/{result['checkpoints']} checkpoints")
    if s3["rmse"] is not None:
        print(f"  3D RMSE {s3['rmse']:.3f} m  horizontal RMSE {sh['rmse']:.3f} m  vertical bias {result['vertical_bias_m']:+.3f} m")
    if sa:
        print(f"  3D RMSE after SE3 alignment {sa['rmse']:.3f} m")
    for env, s in result["by_env"].items():
        print(f"  {env:<11} n={s['n']:<3} RMSE 3D {s['rmse_3d']:.3f} m  horizontal {s['rmse_horizontal']:.3f} m")
    for st, s in result.get("by_status", {}).items():
        print(f"  status {st:<4} n={s['n']:<3} RMSE 3D {s['rmse_3d']:.3f} m  horizontal {s['rmse_horizontal']:.3f} m")
    if args.out:
        write_outputs(args.out, result, args.name, args)
        print(f"  wrote {args.out}/metrics.json, report.md, checkpoints.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
