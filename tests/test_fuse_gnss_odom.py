"""Tests for scripts/fuse_gnss_odom.py on a synthetic drifting odometry."""

from __future__ import annotations

import json
import math
import random
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import fuse_gnss_odom as fg  # noqa: E402
import geodesy  # noqa: E402
from eval_trajectory import qmul, qrot  # noqa: E402

ORIGIN = (48.78, 9.17, 300.0)
LEVER = (0.02, -0.02, 0.09)


def scenario(false_fix_after_outage=True, seed=3):
    """Truth: a 300 m lap at 1 m/s. Odometry: own frame (yaw 50 deg, offset) plus yaw drift 0.5 deg/100 m.

    GNSS: 10 Hz RTK with 2 cm noise, an outage from 120 to 200 s, a single 0.5 m false fix
    right after it, and a 1 s burst of 1 m jumps at 250 s.
    """
    rnd = random.Random(seed)
    frame_yaw, frame_off = math.radians(50.0), (5.0, -3.0, 0.2)
    qf_inv = (0.0, 0.0, -math.sin(frame_yaw / 2), math.cos(frame_yaw / 2))
    odom, truth, fixes = [], [], []
    drift_yaw, dist = 0.0, 0.0
    prev = None
    for i in range(3001):
        t = 1000.0 + i * 0.1
        a = 2 * math.pi * i / 3000
        p = (50.0 * math.sin(a), 50.0 * (1 - math.cos(a)), 0.0)
        yaw = a
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        if prev:
            dist += math.dist(p, prev)
        prev = p
        drift_yaw = math.radians(0.5) * dist / 100.0
        qd = (0.0, 0.0, math.sin(drift_yaw / 2), math.cos(drift_yaw / 2))
        # odometry = drift rotation about the start, then expressed in the odometry frame
        pd = qrot(qd, p)
        po = qrot(qf_inv, tuple(pd[k] - frame_off[k] for k in range(3)))
        qo = qmul(qf_inv, qmul(qd, q))
        odom.append((t, po, qo))
        truth.append((t, p, q))
        if 120.0 <= t - 1000.0 < 200.0:
            continue
        d = qrot(q, LEVER)
        z = [p[k] + d[k] + rnd.gauss(0, 0.02) for k in range(3)]
        if false_fix_after_outage and abs(t - 1200.0) < 0.05:
            z[2] += 0.5
            z[0] += 0.3
        if 250.0 <= t - 1000.0 < 251.0:
            z[0] += 1.0
        lat, lon, h = geodesy.enu_to_lla(*z, ORIGIN)
        fixes.append((t, lat, lon, h))
    return odom, truth, fixes


def write(tmp: Path, odom, fixes):
    with (tmp / "odom.tum").open("w") as f:
        for t, p, q in odom:
            f.write(f"{t:.3f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")
    with (tmp / "fix.lla").open("w") as f:
        f.write("# timestamp lat lon alt status\n")
        for t, lat, lon, h in fixes:
            f.write(f"{t:.3f} {lat:.11f} {lon:.11f} {h:.5f} 0\n")


def errors(out, truth, t0=0.0, t1=1e9):
    tt = {round(t, 1): p for t, p, _ in truth}
    return [math.dist(p, tt[round(t, 1)]) for t, p, _ in out if round(t, 1) in tt and t0 <= t - 1000.0 < t1]


def run(odom, fixes, **kw):
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        write(tmp, odom, fixes)
        o, f = fg.read_tum(tmp / "odom.tum"), fg.read_fixes(tmp / "fix.lla", ORIGIN, 0)
        if kw.get("gate") == "off":
            fg.CHI2_3DOF["off"] = float("inf")
        try:
            return fg.fuse(o, f, LEVER, **kw)
        finally:
            fg.CHI2_3DOF.pop("off", None)


class FuseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.odom, cls.truth, cls.fixes = scenario()

    def test_tracks_drifting_odometry_and_rejects_false_fixes(self):
        out, summary = run(self.odom, self.fixes)
        self.assertGreater(len(out), 2800)
        with_gnss = errors(out, self.truth, 0, 120) + errors(out, self.truth, 210, 300)
        self.assertLess(math.sqrt(sum(e * e for e in with_gnss) / len(with_gnss)), 0.06)
        self.assertLess(max(errors(out, self.truth, 210, 300)), 0.1)  # false fix and jump burst ignored
        self.assertGreater(summary["fixes_rejected"], 0)

    def test_gate_without_reacquisition_check_locks_out(self):
        # the false fix right after the outage passes the loose gate, then the gate rejects the good fixes
        out, _ = run(self.odom, self.fixes, confirm=1)
        self.assertGreater(max(errors(out, self.truth, 210, 300)), 0.5)

    def test_without_gate_jumps_get_in(self):
        out, _ = run(self.odom, self.fixes, gate="off", confirm=1)
        self.assertGreater(max(errors(out, self.truth, 250, 260)), 0.5)

    def test_cli_writes_outputs(self):
        odom, _, fixes = scenario(false_fix_after_outage=False)
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            write(tmp, odom, fixes)
            out = tmp / "fused" / "fused.tum"
            subprocess.run([sys.executable, str(REPO / "scripts" / "fuse_gnss_odom.py"), str(tmp / "odom.tum"),
                            str(tmp / "fix.lla"), "--origin", *map(str, ORIGIN), "--antenna-lever", *map(str, LEVER),
                            "--out", str(out)], check=True, capture_output=True)
            summary = json.loads(out.with_suffix(".json").read_text())
            self.assertGreater(summary["fixes_used"], 100)
            self.assertTrue((tmp / "fused" / "fused_fixes.csv").exists())
            self.assertGreater(len(out.read_text().splitlines()), 2800)


if __name__ == "__main__":
    unittest.main()
