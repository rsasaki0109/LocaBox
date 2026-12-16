"""Tests for scripts/eval_trajectory.py and scripts/bag_to_tum.py (standard library only)."""

from __future__ import annotations

import math
import random
import sqlite3
import struct
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import bag_to_tum  # noqa: E402
import eval_trajectory as ev  # noqa: E402
from bag_io import MCAP_MAGIC  # noqa: E402


def circle(n=400, duration=40.0, radius=15.0):
    poses = []
    for i in range(n):
        t = i * duration / n
        a = 2 * math.pi * t / duration
        yaw = a + math.pi / 2
        poses.append((t, (radius * math.cos(a), radius * math.sin(a), 1.0 + 0.2 * math.sin(3 * a)),
                      (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))))
    return poses


def transform(poses, q, tr, noise=0.0, seed=1):
    rnd = random.Random(seed)
    out = []
    for t, p, o in poses:
        r = ev.qrot(q, p)
        out.append((t, tuple(r[k] + tr[k] + rnd.gauss(0, noise) for k in range(3)), ev.qmul(q, o)))
    return out


def axis_quat(axis, deg):
    s = math.sin(math.radians(deg) / 2)
    n = math.sqrt(sum(a * a for a in axis))
    return (axis[0] / n * s, axis[1] / n * s, axis[2] / n * s, math.cos(math.radians(deg) / 2))


class EvalTests(unittest.TestCase):
    def test_identity_is_zero(self):
        ref = circle()
        r = ev.evaluate(ref, ref)
        self.assertAlmostEqual(r["ate"]["rmse"], 0.0, places=9)
        self.assertAlmostEqual(r["availability"], 1.0)

    def test_se3_alignment_recovers_rigid_transform(self):
        ref = circle()
        q = ev.qmul(axis_quat((0, 0, 1), 37), axis_quat((1, 0.3, 0), 8))
        est = transform(ref, q, (12.0, -4.0, 2.5), noise=0.01)
        self.assertGreater(ev.evaluate(est, ref, "none")["ate"]["rmse"], 5.0)
        r = ev.evaluate(est, ref, "se3")
        self.assertLess(r["ate"]["rmse"], 0.03)
        self.assertLess(r["rpe"]["rmse"], 0.03)

    def test_yaw_alignment(self):
        ref = circle()
        est = transform(ref, axis_quat((0, 0, 1), -63), (3.0, 7.0, -1.0), noise=0.005)
        r = ev.evaluate(est, ref, "yaw")
        self.assertLess(r["ate"]["rmse"], 0.02)
        self.assertAlmostEqual(r["alignment"]["yaw_deg"], 63.0, delta=0.2)

    def test_availability_and_outage(self):
        ref = circle()
        est = [p for p in ref if not (10.0 <= p[0] < 14.0)]
        r = ev.evaluate(est, ref, avail_tol=0.5)
        self.assertAlmostEqual(r["longest_outage_s"], 4.1, delta=0.01)
        self.assertAlmostEqual(r["availability"], 1 - 3.0 / 40, delta=0.01)

    def test_ref_offset_and_interpolation(self):
        ref = circle(n=4000)  # dense truth
        offset = (-0.14, 0.0, 0.415)
        antenna = ev.apply_offset(ref, offset)[5::40]
        est = [(t + 0.0013, p, (0.0, 0.0, 0.0, 1.0)) for t, p, _ in antenna]  # off-grid stamps
        self.assertGreater(ev.evaluate(est, ref)["ate"]["rmse"], 0.1)
        self.assertLess(ev.evaluate(est, ref, ref_offset=offset)["ate"]["rmse"], 0.005)

    def test_cli_outputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            ref = circle()
            ev.write_tum(d / "ref.tum", ref)
            ev.write_tum(d / "est.tum", transform(ref, axis_quat((0, 0, 1), 10), (1, 2, 0)))
            r = ev.evaluate(ev.read_tum(d / "est.tum"), ev.read_tum(d / "ref.tum"), "yaw")
            ev.write_outputs(d / "run", r, "test", d / "est.tum", d / "ref.tum")
            for f in ("metrics.json", "report.md", "errors.csv", "trajectory_estimated.tum", "trajectory_reference.tum"):
                self.assertTrue((d / "run" / f).exists(), f)


# ---------------------------------------------------------------- bag_to_tum with hand-built CDR

class CdrWriter:
    def __init__(self):
        self.b = bytearray(b"\x00\x01\x00\x00")

    def _al(self, n):
        while (len(self.b) - 4) % n:
            self.b.append(0)

    def put(self, fmt, size, v):
        self._al(size)
        self.b += struct.pack("<" + fmt, v)

    def string(self, s):
        raw = s.encode() + b"\x00"
        self.put("I", 4, len(raw))
        self.b += raw

    def header(self, ns, frame):
        self.put("i", 4, ns // 1_000_000_000)
        self.put("I", 4, ns % 1_000_000_000)
        self.string(frame)


def odometry(ns, p, q):
    w = CdrWriter()
    w.header(ns, "map")
    w.string("rig_base")
    for v in (*p, *q):
        w.put("d", 8, v)
    for _ in range(36 + 6 + 36):
        w.put("d", 8, 0.0)
    return bytes(w.b)


def navsatfix(ns, status, lat, lon, alt):
    w = CdrWriter()
    w.header(ns, "gnss_link")
    w.put("b", 1, status)
    w.put("H", 2, 15)
    for v in (lat, lon, alt):
        w.put("d", 8, v)
    for _ in range(9):
        w.put("d", 8, 0.0)
    w.put("B", 1, 2)
    return bytes(w.b)


def rec(op, body):
    return struct.pack("<BQ", op, len(body)) + body


def s(text):
    raw = text.encode()
    return struct.pack("<I", len(raw)) + raw


def write_mcap(path, channels, messages):
    out = bytearray(MCAP_MAGIC) + rec(1, s("ros2") + s("test"))
    for cid, (topic, typ) in enumerate(channels):
        out += rec(3, struct.pack("<H", cid + 1) + s(typ) + s("ros2msg") + struct.pack("<I", 0))
        out += rec(4, struct.pack("<HH", cid, cid + 1) + s(topic) + s("cdr") + struct.pack("<I", 0))
    for seq, (cid, t, data) in enumerate(messages):
        out += rec(5, struct.pack("<HIQQ", cid, seq, t, t) + data)
    out += rec(0x0F, struct.pack("<I", 0)) + rec(2, struct.pack("<QQI", 0, 0, 0)) + MCAP_MAGIC
    path.write_bytes(bytes(out))


class BagToTumTests(unittest.TestCase):
    def test_mcap_odometry_and_navsatfix(self):
        origin = (35.6812, 139.7671, 40.0)
        msgs = []
        for i in range(10):
            ns = 1_700_000_000_000_000_000 + i * 100_000_000
            msgs.append((0, ns + 2_500_000, odometry(ns, (i * 1.0, 2.0, 0.5), (0.0, 0.0, 0.0, 1.0))))
            east, north = i * 1.0, 2.0
            lat = origin[0] + math.degrees(north / 6378137.0)
            lon = origin[1] + math.degrees(east / (6378137.0 * math.cos(math.radians(origin[0]))))
            msgs.append((1, ns + 900, navsatfix(ns, -1 if i == 3 else 2, lat, lon, 40.5)))
        with tempfile.TemporaryDirectory() as tmp:
            bag = Path(tmp) / "t.mcap"
            write_mcap(bag, [("/odom", "nav_msgs/msg/Odometry"), ("/fix", "sensor_msgs/msg/NavSatFix")], msgs)
            odom, info = bag_to_tum.extract(bag, "/odom")
            self.assertEqual(len(odom), 10)
            self.assertAlmostEqual(odom[4][1], 4.0)
            self.assertAlmostEqual(odom[4][0], 1_700_000_000.4, places=6)
            fixes, info = bag_to_tum.extract(bag, "/fix", origin=origin, geo="sphere")
            self.assertEqual(len(fixes), 9)
            self.assertEqual(info["skipped_no_fix"], 1)
            for (t, x, y, z, *_), (_, ox, oy, oz, *__) in zip(fixes, [o for i, o in enumerate(odom) if i != 3]):
                self.assertAlmostEqual(x, ox, places=6)
                self.assertAlmostEqual(y, oy, places=6)
                self.assertAlmostEqual(z, 0.5, places=6)
            log_stamped, _ = bag_to_tum.extract(bag, "/odom", stamp="log")
            self.assertAlmostEqual(log_stamped[0][0] - odom[0][0], 2.5e-3, delta=1e-6)  # float64 epoch seconds resolve ~0.24 us

    def test_sqlite_odometry(self):
        with tempfile.TemporaryDirectory() as tmp:
            db = Path(tmp) / "b.db3"
            with closing(sqlite3.connect(db)) as c:
                c.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, offered_qos_profiles TEXT)")
                c.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
                c.execute("INSERT INTO topics VALUES(1, '/gt', 'nav_msgs/msg/Odometry', 'cdr', '')")
                for i in range(5):
                    c.execute("INSERT INTO messages VALUES(?, 1, ?, ?)", (i + 1, i * 10, odometry(i * 1_000_000, (0.0, i * 2.0, 0.0), (0.0, 0.0, 0.0, 1.0))))
                c.commit()
            poses, info = bag_to_tum.extract(db, "/gt")
            self.assertEqual([p[2] for p in poses], [0.0, 2.0, 4.0, 6.0, 8.0])
            self.assertEqual(info["type"], "nav_msgs/msg/Odometry")


if __name__ == "__main__":
    unittest.main()
