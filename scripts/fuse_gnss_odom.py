#!/usr/bin/env python3
"""Causal GNSS + odometry fusion: estimate the drifting map <- odom transform.

The odometry (for example FAST-LIO) is locally accurate but drifts and lives in
its own frame. GNSS fixes are absolute but can be wrong. This script keeps a
6-DoF transform T (map ENU <- odometry frame) as the state of an error-state
Kalman filter:

- process: T is a random walk whose variance grows with distance travelled
  (odometry drift) and slowly with time. Yaw drifts; roll and pitch barely do,
  because the odometry sees gravity
- fixes are used at most once per --min-fix-interval seconds, since GNSS errors
  are correlated over seconds
- measurement: each fix observes the antenna position, T * (odometry pose * lever)
- gate: a fix is used only if its innovation passes a chi-square test against
  the predicted covariance, so fixes that disagree with the odometry are dropped
- re-acquisition: after an outage the absolute gate is loose, so --confirm
  consecutive fixes must also agree with each other through the odometry
- start: wait until fixes cover --init-span meters, then fit T rigidly to them

Only past data is used for each output pose (online). Output is a TUM file of
the body pose in the ENU frame around --origin, plus a JSON summary.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import geodesy
from eval_trajectory import align, qmul, qrot

CHI2_3DOF = {0.99: 11.345, 0.999: 16.266, 0.9999: 21.108}


# --- small 3x3 / 6x6 linear algebra (lists) ---------------------------------

def mat_from_quat(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def quat_exp(v):
    th = math.sqrt(sum(c * c for c in v))
    if th < 1e-12:
        return (v[0] / 2, v[1] / 2, v[2] / 2, 1.0)
    s = math.sin(th / 2) / th
    return (v[0] * s, v[1] * s, v[2] * s, math.cos(th / 2))


def skew(v):
    return [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def transpose(a):
    return [list(r) for r in zip(*a)]


def inv3(m):
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    return [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
            [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
            [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]


def add(a, b):
    return [[a[i][j] + b[i][j] for j in range(len(a[0]))] for i in range(len(a))]


def diag(values):
    return [[values[i] if i == j else 0.0 for j in range(len(values))] for i in range(len(values))]


# --- I/O ----------------------------------------------------------------------

def read_tum(path: Path):
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        p = line.split()
        if len(p) == 8 and not p[0].startswith("#"):
            out.append((float(p[0]), tuple(map(float, p[1:4])), tuple(map(float, p[4:8]))))
    out.sort(key=lambda r: r[0])
    return out


def read_fixes(path: Path, origin, min_status: int):
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        p = line.split()
        if not p or p[0].startswith("#"):
            continue
        status = int(float(p[4])) if len(p) > 4 else 0
        if status < min_status:
            continue
        lat, lon, h = map(float, p[1:4])
        out.append((float(p[0]), geodesy.lla_to_enu(lat, lon, h, origin), status))
    out.sort(key=lambda r: r[0])
    return out


# --- filter -------------------------------------------------------------------

class TransformFilter:
    """Error state [d_theta (3), d_t (3)]: T' = x -> Exp(d_theta) (R x + t) + d_t (rotation about the map origin)."""

    def __init__(self, q, t, sigma_rot, sigma_pos):
        self.q, self.t = q, list(t)
        self.P = diag([sigma_rot ** 2] * 3 + [sigma_pos ** 2] * 3)

    def apply(self, p):
        r = qrot(self.q, p)
        return (r[0] + self.t[0], r[1] + self.t[1], r[2] + self.t[2])

    def predict(self, dist, dt, pivot, k_pos, k_yaw, k_tilt, q_time):
        """Random walk: variance k^2 per meter travelled plus q_time per second; rotation pivots at `pivot`.

        LIO sees gravity through the IMU, so roll and pitch barely drift (k_tilt); yaw does (k_yaw).
        """
        var_tilt = k_tilt ** 2 * dist
        var_yaw = k_yaw ** 2 * dist + (q_time * 1e-3) ** 2 * dt
        var_pos = k_pos ** 2 * dist + q_time ** 2 * dt
        g = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)] + skew(pivot)
        q_rot = matmul(matmul(g, diag([var_tilt, var_tilt, var_yaw])), transpose(g))
        for i in range(6):
            for j in range(6):
                self.P[i][j] += q_rot[i][j]
        for i in range(3, 6):
            self.P[i][i] += var_pos

    def innovation(self, a_odom, z, r_meas):
        ra = qrot(self.q, a_odom)
        pred = (ra[0] + self.t[0], ra[1] + self.t[1], ra[2] + self.t[2])
        # perturbation x -> Exp(d_theta) (R x + t) + d_t, so d(h)/d(theta) = -[R a + t]x
        h = [[-v for v in row] for row in skew(pred)]
        H = [h[i] + [1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
        y = [z[i] - pred[i] for i in range(3)]
        S = add(matmul(matmul(H, self.P), transpose(H)), r_meas)
        Si = inv3(S)
        d2 = sum(y[i] * Si[i][j] * y[j] for i in range(3) for j in range(3))
        return y, H, S, Si, d2

    def update(self, y, H, Si):
        K = matmul(matmul(self.P, transpose(H)), Si)
        dx = [sum(K[i][j] * y[j] for j in range(3)) for i in range(6)]
        self.q = qmul(quat_exp(dx[0:3]), self.q)
        n = math.sqrt(sum(c * c for c in self.q))
        self.q = tuple(c / n for c in self.q)
        dtheta = dx[0:3]
        # the rotation perturbation is about the map origin: t' = Exp(dtheta) t + dt
        rt = qrot(quat_exp(dtheta), self.t)
        self.t = [rt[i] + dx[3 + i] for i in range(3)]
        KH = matmul(K, H)
        ikh = [[(1.0 if i == j else 0.0) - KH[i][j] for j in range(6)] for i in range(6)]
        self.P = matmul(ikh, self.P)
        self.P = [[(self.P[i][j] + self.P[j][i]) / 2 for j in range(6)] for i in range(6)]


def interp_pose(odom, times, t):
    import bisect
    i = bisect.bisect_left(times, t)
    if i <= 0 or i >= len(odom):
        return None
    (ta, pa, qa), (tb, pb, qb) = odom[i - 1], odom[i]
    if tb - ta > 0.5:
        return None
    w = (t - ta) / (tb - ta)
    return tuple(pa[k] + w * (pb[k] - pa[k]) for k in range(3)), qa if w < 0.5 else qb


class GnssOdomFusion:
    """Incremental fusion, usable offline (fuse()) and in a ROS 2 node.

    Feed fixes with add_fix() as they arrive and odometry with add_odom(). A fix is
    processed when the first odometry sample after it arrives, so its antenna position
    can be interpolated. add_odom() returns the fused body pose (t, position, quaternion)
    in ENU, or None before initialization.
    """

    def __init__(self, lever, sigma_h=0.02, sigma_v=0.04, k_pos=0.03, k_yaw=math.radians(0.05),
                 k_tilt=math.radians(0.002), q_time=0.001, gate=0.999, init_span=10.0, init_max_resid=0.1,
                 min_fix_interval=1.0, reacquire_after=5.0, confirm=5, rel_gate=4.0, history_s=10.0):
        self.lever = lever
        self.sigma_h, self.sigma_v = sigma_h, sigma_v
        self.k_pos, self.k_yaw, self.k_tilt, self.q_time = k_pos, k_yaw, k_tilt, q_time
        self.gate, self.chi2 = gate, CHI2_3DOF[gate]
        self.init_span, self.init_max_resid = init_span, init_max_resid
        self.min_fix_interval, self.reacquire_after = min_fix_interval, reacquire_after
        self.confirm, self.rel_gate, self.history_s = confirm, rel_gate, history_s
        self.r_meas = diag([sigma_h ** 2, sigma_h ** 2, sigma_v ** 2])
        self.odom, self.times, self.queue = [], [], []
        self.filt, self.start_t, self.init = None, None, []
        self.used = self.rejected = self.fixes_total = 0
        self.gaps, self.log, self.pending = [], [], []
        self.prev_fix_t = self.last_t = self.last_used = None
        self.last_p = None

    @property
    def initialized(self) -> bool:
        return self.filt is not None

    def add_fix(self, t, z_enu):
        self.fixes_total += 1
        self.queue.append((t, z_enu))

    def add_odom(self, t, p, q):
        self.odom.append((t, p, q))
        self.times.append(t)
        while self.queue and self.queue[0][0] < t:
            self._process_fix(*self.queue.pop(0))
        if self.times[0] < t - self.history_s:
            k = next(i for i, tt in enumerate(self.times) if tt >= t - self.history_s)
            del self.odom[:k], self.times[:k]
        if self.filt is None or t < self.start_t:
            return None
        self._predict(t, p)
        return t, self.filt.apply(p), qmul(self.filt.q, q)

    def _antenna(self, t):
        pose = interp_pose(self.odom, self.times, t)
        if pose is None:
            return None, None
        p, q = pose
        d = qrot(q, self.lever)
        return p, (p[0] + d[0], p[1] + d[1], p[2] + d[2])

    def _predict(self, t, p_now):
        dist = math.dist(p_now, self.last_p) if self.last_p else 0.0
        self.filt.predict(dist, max(0.0, t - self.last_t), self.filt.apply(p_now), self.k_pos, self.k_yaw,
                          self.k_tilt, self.q_time)
        self.last_t, self.last_p = t, p_now

    def _initialize(self, t, a, z):
        init = self.init
        init.append((a, z))
        if math.hypot(z[0] - init[0][1][0], z[1] - init[0][1][1]) < self.init_span or len(init) < 10:
            return
        q, tr = align([p for p, _ in init], [r for _, r in init], "se3")
        resid = [math.dist(qrot(q, p), tuple(r[k] - tr[k] for k in range(3))) for p, r in init]
        rms = math.sqrt(sum(v * v for v in resid) / len(resid))
        if rms > self.init_max_resid:
            self.init = init[len(init) // 2:]  # drop the older half and keep waiting
            return
        self.filt = TransformFilter(q, tr, sigma_rot=max(rms / self.init_span, math.radians(0.2)),
                                    sigma_pos=max(rms, 0.05))
        self.start_t = self.prev_fix_t = self.last_t = self.last_used = t

    def _process_fix(self, t, z):
        p_now, a = self._antenna(t)
        if a is None:
            return
        if self.filt is None:
            self._initialize(t, a, z)
            return
        self._predict(t, p_now)
        if t - self.prev_fix_t < self.min_fix_interval:
            return  # GNSS errors are correlated over seconds: do not treat 10 Hz fixes as independent
        since_prev = t - self.prev_fix_t
        self.prev_fix_t = t
        filt = self.filt
        y, H, S, Si, d2 = filt.innovation(a, z, self.r_meas)
        passes = d2 <= self.chi2
        std_h, std_u = math.sqrt(S[0][0] + S[1][1]), math.sqrt(S[2][2])
        if t - self.last_used <= self.reacquire_after:
            self.log.append((t, since_prev, y, std_h, std_u, d2, passes))
            if not passes:
                self.rejected += 1
                return
            filt.update(y, H, Si)
            self.used += 1
            self.last_used = t
            return
        # re-acquisition after an outage: the absolute gate is loose here, so also require
        # `confirm` consecutive fixes whose relative motion agrees with the odometry
        ok = passes
        if ok and self.pending:
            pt, pa, pz = self.pending[-1]
            ra = qrot(filt.q, tuple(a[k] - pa[k] for k in range(3)))
            r = [z[k] - pz[k] - ra[k] for k in range(3)]
            ok = (t - pt <= 1.5 * self.min_fix_interval and math.hypot(r[0], r[1]) <= self.rel_gate * self.sigma_h
                  and abs(r[2]) <= self.rel_gate * self.sigma_v)
        self.log.append((t, since_prev, y, std_h, std_u, d2, ok))
        if not ok:
            self.rejected += len(self.pending) + 1
            self.pending = []
            return
        self.pending.append((t, a, z))
        if len(self.pending) < self.confirm:
            return
        self.gaps.append(t - self.last_used)
        for pt, pa, pz in self.pending:
            y, H, _, Si, d2 = filt.innovation(pa, pz, self.r_meas)
            if d2 <= self.chi2:
                filt.update(y, H, Si)
                self.used += 1
            else:
                self.rejected += 1
        self.pending = []
        self.last_used = t

    def position_std(self):
        """1-sigma horizontal and vertical uncertainty of the frame translation (m)."""
        if self.filt is None:
            return None
        P = self.filt.P
        return math.sqrt(P[3][3] + P[4][4]), math.sqrt(P[5][5])

    def summary(self):
        return {"start_time": self.start_t, "init_fixes": len(self.init), "fixes_used": self.used,
                "fixes_rejected": self.rejected, "fixes_tested": len(self.log), "fixes_total": self.fixes_total,
                "longest_fix_gap_s": max(self.gaps) if self.gaps else 0.0,
                "params": {"sigma_h": self.sigma_h, "sigma_v": self.sigma_v, "k_pos": self.k_pos,
                           "k_yaw_deg": math.degrees(self.k_yaw), "k_tilt_deg": math.degrees(self.k_tilt),
                           "q_time": self.q_time, "gate": self.gate, "init_span": self.init_span,
                           "min_fix_interval": self.min_fix_interval, "reacquire_after": self.reacquire_after,
                           "confirm": self.confirm, "rel_gate": self.rel_gate}}


def fuse(odom, fixes, lever, **params):
    """Offline driver: feeds fixes and odometry in time order through GnssOdomFusion."""
    core = GnssOdomFusion(lever, **params)
    for t, z, _ in fixes:
        core.add_fix(t, z)
    out = []
    for t, p, q in odom:
        pose = core.add_odom(t, p, q)
        if pose is not None:
            out.append(pose)
    if not core.initialized:
        raise SystemExit("never initialized: no fixes spanning --init-span with a consistent rigid fit")
    summary = core.summary()
    summary["log"] = core.log
    return out, summary


def main() -> int:
    p = argparse.ArgumentParser(description="Causal fusion of odometry (TUM) with GNSS fixes (lla).")
    p.add_argument("odometry", type=Path, help="TUM odometry in its own frame.")
    p.add_argument("fixes", type=Path, help="'timestamp lat lon alt status' (bag_to_tum.py --format lla).")
    p.add_argument("--origin", type=float, nargs=3, required=True, metavar=("LAT", "LON", "ALT"))
    p.add_argument("--antenna-lever", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"),
                   help="Body-frame offset from the odometry pose to the GNSS antenna.")
    p.add_argument("--min-status", type=int, default=0, help="Ignore fixes below this status.")
    p.add_argument("--sigma-h", type=float, default=0.02, help="Fix horizontal std (m).")
    p.add_argument("--sigma-v", type=float, default=0.04, help="Fix vertical std (m).")
    p.add_argument("--k-pos", type=float, default=0.03, help="Odometry position drift, m per sqrt(m) travelled.")
    p.add_argument("--k-yaw-deg", type=float, default=0.05, help="Odometry yaw drift, deg per sqrt(m).")
    p.add_argument("--k-tilt-deg", type=float, default=0.002, help="Odometry roll/pitch drift, deg per sqrt(m).")
    p.add_argument("--min-fix-interval", type=float, default=1.0,
                   help="Use at most one fix per this many seconds (GNSS errors are time-correlated).")
    p.add_argument("--gate", type=float, choices=sorted(CHI2_3DOF), default=0.999, help="Chi-square gate probability.")
    p.add_argument("--no-gate", action="store_true", help="Use every fix (for comparison).")
    p.add_argument("--reacquire-after", type=float, default=5.0,
                   help="After this long without a used fix, require --confirm consistent fixes first (s).")
    p.add_argument("--confirm", type=int, default=5, help="Consecutive consistent fixes needed to re-acquire.")
    p.add_argument("--init-span", type=float, default=10.0, help="Fix spread (m) needed before starting.")
    p.add_argument("--out", type=Path, required=True, help="Output TUM (body pose in ENU).")
    args = p.parse_args()

    odom = read_tum(args.odometry)
    fixes = read_fixes(args.fixes, tuple(args.origin), args.min_status)
    gate = args.gate
    if args.no_gate:
        CHI2_3DOF["off"] = float("inf")
        gate = "off"
    out, summary = fuse(odom, fixes, tuple(args.antenna_lever), sigma_h=args.sigma_h, sigma_v=args.sigma_v,
                        k_pos=args.k_pos, k_yaw=math.radians(args.k_yaw_deg), k_tilt=math.radians(args.k_tilt_deg),
                        gate=gate, init_span=args.init_span, min_fix_interval=args.min_fix_interval,
                        reacquire_after=args.reacquire_after, confirm=args.confirm)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", encoding="utf-8") as f:
        for t, pm, q in out:
            f.write(f"{t:.9f} {pm[0]:.6f} {pm[1]:.6f} {pm[2]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")
    summary.update({"odometry": str(args.odometry), "fixes_file": str(args.fixes), "origin": args.origin,
                    "poses_out": len(out), "poses_in": len(odom)})
    log = summary.pop("log")
    with args.out.with_name(args.out.stem + "_fixes.csv").open("w", encoding="utf-8") as f:
        f.write("timestamp,since_prev_fix_s,innov_e,innov_n,innov_u,pred_std_h,pred_std_u,d2,accepted\n")
        for t, dtp, y, sh, su, d2, acc in log:
            f.write(f"{t:.3f},{dtp:.2f},{y[0]:.4f},{y[1]:.4f},{y[2]:.4f},{sh:.4f},{su:.4f},{d2:.2f},{int(acc)}\n")
    args.out.with_suffix(".json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {len(out)}/{len(odom)} poses to {args.out}; fixes used {summary['fixes_used']}, "
          f"rejected {summary['fixes_rejected']} of {summary['fixes_total']}; start {summary['start_time']:.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
