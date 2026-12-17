"""Tests for the point cloud map tools (scripts/pcd_map.py, build_map.py, localize_on_map.py)."""

from __future__ import annotations

import math
import struct
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None
try:
    import scipy  # noqa: F401
except ImportError:  # pragma: no cover
    scipy = None


class CdrWriter:
    def __init__(self):
        self.buf = bytearray(b"\x00\x01\x00\x00")

    def _align(self, n):
        while (len(self.buf) - 4) % n:
            self.buf.append(0)

    def put(self, fmt, value):
        size = struct.calcsize("<" + fmt)
        self._align(size)
        self.buf += struct.pack("<" + fmt, value)

    def string(self, s):
        raw = s.encode() + b"\x00"
        self.put("I", len(raw))
        self.buf += raw


def pointcloud2(stamp_ns, frame, pts, extra_field=True):
    """sensor_msgs/PointCloud2 CDR with x y z (+ intensity) float32."""
    w = CdrWriter()
    w.put("i", stamp_ns // 10**9)
    w.put("I", stamp_ns % 10**9)
    w.string(frame)
    w.put("I", 1)
    w.put("I", len(pts))
    names = ["x", "y", "z"] + (["intensity"] if extra_field else [])
    w.put("I", len(names))
    for i, name in enumerate(names):
        w.string(name)
        w.put("I", 4 * i)
        w.put("B", 7)
        w.put("I", 1)
    w.put("B", 0)
    step = 4 * len(names)
    w.put("I", step)
    w.put("I", step * len(pts))
    data = b"".join(struct.pack("<" + "f" * len(names), *p, *([9.0] if extra_field else [])) for p in pts)
    w.put("I", len(data))
    w.buf += data
    w.put("B", 1)
    return bytes(w.buf)


def room(rng, n=40000):
    """Points on the walls, floor and a few boxes of a 30 x 20 x 6 m hall (not symmetric)."""
    pts = []
    for _ in range(n):
        face = rng.integers(0, 8)
        u, v = rng.random(), rng.random()
        if face == 0:
            pts.append((30 * u, 20 * v, 0.0))
        elif face == 1:
            pts.append((0.0, 20 * u, 6 * v))
        elif face == 2:
            pts.append((30.0, 20 * u, 6 * v))
        elif face == 3:
            pts.append((30 * u, 0.0, 6 * v))
        elif face == 4:
            pts.append((30 * u, 20.0, 6 * v))
        elif face == 5:  # box 1 side walls
            pts.append((8.0, 4 + 3 * u, 2 * v))
        elif face == 6:
            pts.append((8 + 5 * u, 4.0, 2 * v))
        else:  # slanted panel
            pts.append((20 + 4 * u, 12 + 2 * u, 3 * v))
    return np.array(pts)


@unittest.skipIf(np is None, "numpy not installed")
class PcdMapTest(unittest.TestCase):
    def test_pcd_roundtrip_and_voxel(self):
        import pcd_map

        pts = np.array([[0.01, 0.02, 0.03], [0.04, 0.05, 0.06], [1.5, -2.0, 3.25]])
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "m.pcd"
            pcd_map.write_pcd(path, pts)
            back = pcd_map.read_pcd(path)
        np.testing.assert_allclose(back, pts, atol=1e-6)
        down = pcd_map.voxel_downsample(pts, 0.1)
        self.assertEqual(len(down), 2)
        np.testing.assert_allclose(sorted(down[:, 0]), [0.025, 1.5], atol=1e-9)

    def test_decode_pointcloud2(self):
        import bag_io
        import pcd_map

        pts = [(1.0, 2.0, 3.0), (-4.5, 0.25, 8.0)]
        cloud = bag_io.decode_pointcloud2(pointcloud2(1_700_000_000_123_000_000, "body", pts))
        self.assertEqual(cloud.frame_id, "body")
        self.assertEqual(cloud.stamp, 1_700_000_000_123_000_000)
        np.testing.assert_allclose(pcd_map.cloud_xyz(cloud), pts)

    def test_quaternion_roundtrip(self):
        import pcd_map

        for q in [(0, 0, 0, 1), (0.1, -0.2, 0.3, 0.9), (0.7, 0.1, -0.1, 0.1), (0.0, 0.0, 1.0, 0.0)]:
            q = np.array(q, dtype=float) / np.linalg.norm(q)
            r = pcd_map.quat_to_matrix(q)
            np.testing.assert_allclose(pcd_map.quat_to_matrix(pcd_map.matrix_to_quat(r)), r, atol=1e-12)


@unittest.skipIf(np is None or scipy is None, "numpy and scipy needed")
class IcpTest(unittest.TestCase):
    def test_point_to_plane_recovers_offset(self):
        import localize_on_map as lm
        import pcd_map

        rng = np.random.default_rng(1)
        world = room(rng)
        pmap = lm.PlaneMap(world)
        truth = np.eye(4)
        truth[:3, :3] = pcd_map.rot_z(math.radians(30))
        truth[:3, 3] = (12.0, 9.0, 1.5)
        local = pcd_map.transform(np.linalg.inv(truth), room(rng, 6000)) + rng.normal(0, 0.01, (6000, 3))
        src = lm.prepare(local, 0.5, 0.0, 100.0, 1500)
        guess = np.eye(4)
        guess[:3, :3] = pcd_map.rot_z(math.radians(33))
        guess[:3, 3] = truth[:3, 3] + (0.4, -0.3, 0.1)
        est, ratio, rmse, _ = lm.icp(pmap, src, guess, 1.0, 30)
        self.assertLess(np.linalg.norm(est[:3, 3] - truth[:3, 3]), 0.03)
        self.assertLess(lm.rotation_angle(est[:3, :3] @ truth[:3, :3].T), 0.2)
        self.assertGreater(ratio, 0.8)
        self.assertLess(rmse, 0.03)


if __name__ == "__main__":
    unittest.main()
