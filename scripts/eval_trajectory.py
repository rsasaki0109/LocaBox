#!/usr/bin/env python3
"""Evaluate an estimated trajectory against a reference (TUM files).

Metrics (positions only, so GNSS fixes without orientation work too):
- ATE: absolute position error after alignment (RMSE / mean / median / p95 / max,
  3D and horizontal)
- RPE: error of the position change over a fixed time delta
- pose availability: share of reference timestamps with an estimate within
  --avail-tol seconds, plus the longest outage

Alignment (--align):
- none: both trajectories are already in the same frame (for example the sim's `map`)
- yaw:  rotation about z + translation (4-DoF, for gravity-aligned odometry)
- se3:  full rotation + translation (Horn's closed form)

--ref-offset moves the reference from its body frame to the sensor being
evaluated, using the reference orientation. Example: evaluate a GNSS antenna
against a `rig_base` ground truth with `--ref-offset -0.14 0 0.415`.

Writes, when --out is given (layout from docs/interfaces.md):
  metrics.json, report.md, errors.csv,
  trajectory_estimated.tum (aligned), trajectory_reference.tum (associated)

Standard library only.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path
from typing import Any

Pose = tuple[float, tuple[float, float, float], tuple[float, float, float, float]]


# ---------------------------------------------------------------- math helpers

def qrot(q: tuple[float, ...], v: tuple[float, ...]) -> tuple[float, float, float]:
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)


def qmul(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, float, float, float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def jacobi_eigen(m: list[list[float]]) -> tuple[list[float], list[list[float]]]:
    """Eigen-decomposition of a small symmetric matrix. Returns (values, vectors as columns)."""
    n = len(m)
    a = [row[:] for row in m]
    v = [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]
    for _ in range(100):
        off = sum(a[i][j] ** 2 for i in range(n) for j in range(n) if i != j)
        if off < 1e-22:
            break
        for p in range(n - 1):
            for q in range(p + 1, n):
                if abs(a[p][q]) < 1e-300:
                    continue
                theta = (a[q][q] - a[p][p]) / (2 * a[p][q])
                t = math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1))
                c = 1 / math.sqrt(t * t + 1)
                s = t * c
                for k in range(n):
                    akp, akq = a[k][p], a[k][q]
                    a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
                for k in range(n):
                    apk, aqk = a[p][k], a[q][k]
                    a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
                for k in range(n):
                    vkp, vkq = v[k][p], v[k][q]
                    v[k][p], v[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    return [a[i][i] for i in range(n)], v


def centroid(points: list[tuple[float, ...]]) -> tuple[float, float, float]:
    n = len(points)
    return (sum(p[0] for p in points) / n, sum(p[1] for p in points) / n, sum(p[2] for p in points) / n)


def align(est: list[tuple[float, ...]], ref: list[tuple[float, ...]], mode: str) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Return (quaternion, translation) mapping estimate positions onto the reference."""
    identity = ((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    if mode == "none" or len(est) < 2:
        return identity
    ce, cr = centroid(est), centroid(ref)
    if mode == "yaw":
        num = sum((e[0] - ce[0]) * (r[1] - cr[1]) - (e[1] - ce[1]) * (r[0] - cr[0]) for e, r in zip(est, ref))
        den = sum((e[0] - ce[0]) * (r[0] - cr[0]) + (e[1] - ce[1]) * (r[1] - cr[1]) for e, r in zip(est, ref))
        yaw = math.atan2(num, den)
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    elif mode == "se3":
        s = [[0.0] * 3 for _ in range(3)]
        for e, r in zip(est, ref):
            de = (e[0] - ce[0], e[1] - ce[1], e[2] - ce[2])
            dr = (r[0] - cr[0], r[1] - cr[1], r[2] - cr[2])
            for i in range(3):
                for j in range(3):
                    s[i][j] += de[i] * dr[j]
        (sxx, sxy, sxz), (syx, syy, syz), (szx, szy, szz) = s
        n = [
            [sxx + syy + szz, syz - szy, szx - sxz, sxy - syx],
            [syz - szy, sxx - syy - szz, sxy + syx, szx + sxz],
            [szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy],
            [sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz],
        ]
        values, vectors = jacobi_eigen(n)
        k = max(range(4), key=lambda i: values[i])
        w, x, y, z = (vectors[i][k] for i in range(4))
        q = (x, y, z, w)
    else:
        raise ValueError(f"unknown alignment {mode}")
    rc = qrot(q, ce)
    return q, (cr[0] - rc[0], cr[1] - rc[1], cr[2] - rc[2])


def stats(values: list[float]) -> dict[str, float | None]:
    if not values:
        return {"rmse": None, "mean": None, "median": None, "p95": None, "max": None}
    s = sorted(values)
    return {
        "rmse": math.sqrt(sum(v * v for v in s) / len(s)),
        "mean": sum(s) / len(s),
        "median": s[len(s) // 2] if len(s) % 2 else (s[len(s) // 2 - 1] + s[len(s) // 2]) / 2,
        "p95": s[min(len(s) - 1, int(math.ceil(0.95 * len(s))) - 1)],
        "max": s[-1],
    }


# ---------------------------------------------------------------- IO

def read_tum(path: Path) -> list[Pose]:
    poses: list[Pose] = []
    for line_no, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.replace(",", " ").split()
        if len(parts) != 8:
            raise RuntimeError(f"{path}:{line_no}: expected 8 columns (t x y z qx qy qz qw)")
        v = [float(p) for p in parts]
        poses.append((v[0], (v[1], v[2], v[3]), (v[4], v[5], v[6], v[7])))
    poses.sort(key=lambda p: p[0])
    if not poses:
        raise RuntimeError(f"{path}: no poses")
    return poses


def write_tum(path: Path, poses: list[Pose]) -> None:
    with path.open("w", encoding="utf-8") as handle:
        for t, p, q in poses:
            handle.write(f"{t:.9f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")


# ---------------------------------------------------------------- evaluation

def apply_offset(ref: list[Pose], offset: tuple[float, float, float]) -> list[Pose]:
    if offset == (0.0, 0.0, 0.0):
        return ref
    out = []
    for t, p, q in ref:
        d = qrot(q, offset)
        out.append((t, (p[0] + d[0], p[1] + d[1], p[2] + d[2]), q))
    return out


def associate(est: list[Pose], ref: list[Pose], max_dt: float, interp_gap: float) -> list[tuple[Pose, Pose]]:
    """Pair each estimate with a reference pose: interpolated between neighbors when they are
    at most interp_gap apart, else the nearest one within max_dt."""
    times = [r[0] for r in ref]
    pairs = []
    for e in est:
        t = e[0]
        i = bisect.bisect_left(times, t)
        if 0 < i < len(ref) and times[i] - times[i - 1] <= interp_gap:
            a, b = ref[i - 1], ref[i]
            f = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
            p = tuple(a[1][k] + f * (b[1][k] - a[1][k]) for k in range(3))
            pairs.append((e, (t, p, a[2] if f < 0.5 else b[2])))
            continue
        if i < len(ref) and times[i] == t:
            pairs.append((e, ref[i]))
            continue
        best = min((j for j in (i - 1, i) if 0 <= j < len(ref)), key=lambda j: abs(times[j] - t), default=None)
        if best is not None and abs(times[best] - t) <= max_dt:
            pairs.append((e, ref[best]))
    return pairs


def availability(est_times: list[float], ref_times: list[float], tol: float) -> dict[str, Any]:
    if not ref_times:
        return {"availability": None, "longest_outage_s": None}
    covered = 0
    for t in ref_times:
        i = bisect.bisect_left(est_times, t)
        near = [abs(est_times[j] - t) for j in (i - 1, i) if 0 <= j < len(est_times)]
        covered += bool(near) and min(near) <= tol
    t0, t1 = ref_times[0], ref_times[-1]
    inside = [t for t in est_times if t0 <= t <= t1]
    edges = [t0] + inside + [t1]
    longest = max((b - a for a, b in zip(edges, edges[1:])), default=t1 - t0)
    return {"availability": covered / len(ref_times), "longest_outage_s": longest}


def evaluate(est: list[Pose], ref: list[Pose], align_mode: str = "none", ref_offset=(0.0, 0.0, 0.0),
             max_dt: float = 0.02, interp_gap: float = 0.2, rpe_delta: float = 1.0, avail_tol: float = 1.0) -> dict[str, Any]:
    ref = apply_offset(ref, tuple(ref_offset))
    pairs = associate(est, ref, max_dt, interp_gap)
    if len(pairs) < 2:
        raise RuntimeError(f"only {len(pairs)} estimate/reference pairs matched; check timestamps and --max-dt")
    q, t = align([e[1] for e, _ in pairs], [r[1] for _, r in pairs], align_mode)
    aligned = []
    for e, r in pairs:
        rp = qrot(q, e[1])
        aligned.append(((e[0], (rp[0] + t[0], rp[1] + t[1], rp[2] + t[2]), qmul(q, e[2])), r))
    errors = []
    for e, r in aligned:
        d = tuple(e[1][k] - r[1][k] for k in range(3))
        errors.append((e[0], d, math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2), math.hypot(d[0], d[1])))
    # RPE over a fixed time delta
    times = [e[0] for e, _ in aligned]
    rpe = []
    for i, (e, r) in enumerate(aligned):
        j = bisect.bisect_left(times, e[0] + rpe_delta)
        if j >= len(aligned) or abs(times[j] - (e[0] + rpe_delta)) > 0.1 * rpe_delta:
            continue
        e2, r2 = aligned[j]
        de = [e2[1][k] - e[1][k] for k in range(3)]
        dr = [r2[1][k] - r[1][k] for k in range(3)]
        rpe.append(math.dist(de, dr))
    path_len = sum(math.dist(a[1], b[1]) for a, b in zip(ref, ref[1:]))
    yaw = 2 * math.degrees(math.atan2(q[2], q[3])) if align_mode == "yaw" else None
    return {
        "poses_estimated": len(est),
        "poses_reference": len(ref),
        "pairs": len(pairs),
        "alignment": {"mode": align_mode, "rotation_xyzw": list(q), "translation": list(t), "yaw_deg": yaw},
        "ref_offset": list(ref_offset),
        "reference_path_length_m": path_len,
        "duration_s": ref[-1][0] - ref[0][0],
        "ate": stats([e[2] for e in errors]),
        "ate_horizontal": stats([e[3] for e in errors]),
        "rpe": {"delta_s": rpe_delta, **stats(rpe), "count": len(rpe)},
        **availability([e[0] for e in est], [r[0] for r in ref], avail_tol),
        "_aligned": aligned,
        "_errors": errors,
    }


def fmt(v: float | None, unit: str = "m") -> str:
    if v is None:
        return "-"
    return f"{v * 100:.1f} cm" if unit == "m" and abs(v) < 1 else f"{v:.3f} {unit}"


def write_outputs(out: Path, result: dict[str, Any], name: str, est_path: Path, ref_path: Path) -> None:
    out.mkdir(parents=True, exist_ok=True)
    public = {k: v for k, v in result.items() if not k.startswith("_")}
    public.update({"name": name, "estimate": str(est_path), "reference": str(ref_path)})
    (out / "metrics.json").write_text(json.dumps(public, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    write_tum(out / "trajectory_estimated.tum", [e for e, _ in result["_aligned"]])
    write_tum(out / "trajectory_reference.tum", [r for _, r in result["_aligned"]])
    with (out / "errors.csv").open("w", newline="", encoding="utf-8") as handle:
        w = csv.writer(handle)
        w.writerow(["t", "ex", "ey", "ez", "error_m", "error_horizontal_m"])
        for t, d, e3, eh in result["_errors"]:
            w.writerow([f"{t:.9f}", f"{d[0]:.6f}", f"{d[1]:.6f}", f"{d[2]:.6f}", f"{e3:.6f}", f"{eh:.6f}"])
    a, h, r = result["ate"], result["ate_horizontal"], result["rpe"]
    report = f"""# Trajectory evaluation: {name}

- estimate: `{est_path}` ({result['poses_estimated']} poses)
- reference: `{ref_path}` ({result['poses_reference']} poses, {result['reference_path_length_m']:.1f} m, {result['duration_s']:.1f} s)
- alignment: {result['alignment']['mode']}, reference offset {result['ref_offset']}
- matched pairs: {result['pairs']}

| Metric | RMSE | mean | median | p95 | max |
| --- | --- | --- | --- | --- | --- |
| ATE 3D | {fmt(a['rmse'])} | {fmt(a['mean'])} | {fmt(a['median'])} | {fmt(a['p95'])} | {fmt(a['max'])} |
| ATE horizontal | {fmt(h['rmse'])} | {fmt(h['mean'])} | {fmt(h['median'])} | {fmt(h['p95'])} | {fmt(h['max'])} |
| RPE ({r['delta_s']} s) | {fmt(r['rmse'])} | {fmt(r['mean'])} | {fmt(r['median'])} | {fmt(r['p95'])} | {fmt(r['max'])} |

Pose availability: {result['availability'] * 100:.1f}% (longest outage {result['longest_outage_s']:.2f} s)
"""
    (out / "report.md").write_text(report, encoding="utf-8")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Evaluate an estimated trajectory against a reference (TUM files).")
    p.add_argument("estimate", type=Path, help="Estimated trajectory (TUM).")
    p.add_argument("reference", type=Path, help="Reference trajectory (TUM).")
    p.add_argument("--align", choices=["none", "yaw", "se3"], default="none")
    p.add_argument("--ref-offset", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                   help="Sensor position in the reference body frame (m).")
    p.add_argument("--max-dt", type=float, default=0.02, help="Max time difference for nearest matching (s).")
    p.add_argument("--interp-gap", type=float, default=0.2, help="Interpolate the reference across gaps up to this (s).")
    p.add_argument("--rpe-delta", type=float, default=1.0, help="Time delta for RPE (s).")
    p.add_argument("--avail-tol", type=float, default=1.0, help="Reference time counts as covered if an estimate is this close (s).")
    p.add_argument("--name", default=None, help="Run name for the report.")
    p.add_argument("--out", type=Path, default=None, help="Output directory for metrics.json, report.md, errors.csv, TUM files.")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    try:
        result = evaluate(read_tum(args.estimate), read_tum(args.reference), args.align, tuple(args.ref_offset),
                          args.max_dt, args.interp_gap, args.rpe_delta, args.avail_tol)
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    name = args.name or args.estimate.stem
    a, h, r = result["ate"], result["ate_horizontal"], result["rpe"]
    print(f"{name}: {result['pairs']} pairs, align={args.align}")
    print(f"  ATE 3D         rmse {fmt(a['rmse'])}  max {fmt(a['max'])}")
    print(f"  ATE horizontal rmse {fmt(h['rmse'])}  p95 {fmt(h['p95'])}")
    print(f"  RPE {r['delta_s']} s      rmse {fmt(r['rmse'])}")
    print(f"  availability   {result['availability'] * 100:.1f}%  longest outage {result['longest_outage_s']:.2f} s")
    if args.out:
        write_outputs(args.out, result, name, args.estimate, args.reference)
        print(f"  wrote {args.out}/metrics.json, report.md, errors.csv, trajectory_*.tum")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
