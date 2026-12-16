"""Tests for scripts/geodesy.py, scripts/eval_checkpoints.py and bag_to_tum --format lla."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(REPO / "tests"))

import bag_to_tum  # noqa: E402
import eval_checkpoints as ec  # noqa: E402
import geodesy  # noqa: E402
from test_eval_trajectory import navsatfix, write_mcap  # noqa: E402

ORIGIN = (48.781994775, 9.172948618, 302.572)


class GeodesyTests(unittest.TestCase):
    def test_utm_reference_value(self):
        # reference computed with pyproj EPSG:4258 -> EPSG:25832
        e, n = geodesy.lla_to_utm(ORIGIN[0], ORIGIN[1], 32)
        self.assertAlmostEqual(e, 512705.0126, places=3)
        self.assertAlmostEqual(n, 5403236.0590, places=3)

    def test_utm_round_trip(self):
        for lat, lon in ((48.78, 9.17), (35.68, 139.77), (52.5, 13.4), (0.1, 3.1)):
            zone = int((lon + 180) // 6) + 1
            e, n = geodesy.lla_to_utm(lat, lon, zone)
            la, lo = geodesy.utm_to_lla(e, n, zone)
            self.assertAlmostEqual(la, lat, places=10)
            self.assertAlmostEqual(lo, lon, places=10)

    def test_enu_round_trip_and_scale(self):
        lla = geodesy.enu_to_lla(312.3, -201.7, 5.4, ORIGIN)
        for got, want in zip(geodesy.lla_to_enu(*lla, ORIGIN), (312.3, -201.7, 5.4)):
            self.assertAlmostEqual(got, want, places=6)
        # 1 km east on the ground is ~1 km in UTM near the central meridian (scale ~0.9996)
        e0, n0 = geodesy.lla_to_utm(ORIGIN[0], ORIGIN[1], 32)
        lat, lon, _ = geodesy.enu_to_lla(1000.0, 0.0, 0.0, ORIGIN)
        e1, _ = geodesy.lla_to_utm(lat, lon, 32)
        self.assertAlmostEqual(e1 - e0, 1000.0 * 0.9996, delta=0.05)


def write_case(tmp: Path, yaw_deg=30.0):
    """Trajectory in ENU with a body-frame lever arm; checkpoints at known times."""
    lever = (0.2, -0.1, -0.3)
    yaw = math.radians(yaw_deg)
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    tum, cps = [], ["point_id,easting,northing,height,env,timestamp"]
    for i in range(201):
        t = 1000.0 + i * 0.5
        p = (2.0 * i * 0.5, 0.5 * i * 0.5, 1.0)
        tum.append(f"{t:.3f} {p[0]} {p[1]} {p[2]} {q[0]} {q[1]} {q[2]} {q[3]}")
        if i % 40 == 10:
            dx, dy, dz = ec.qrot(q, lever)
            p = (p[0] + 2.0 * 0.25, p[1] + 0.5 * 0.25, p[2])  # position at the checkpoint time t + 0.25
            lat, lon, h = geodesy.enu_to_lla(p[0] + dx, p[1] + dy, p[2] + dz, ORIGIN)
            e, n = geodesy.lla_to_utm(lat, lon, 32)
            cps.append(f"P{i},{e:.4f},{n:.4f},{h - 48.0:.4f},{'indoor' if i > 100 else 'outdoor'},{t + 0.25}")
    cps.append("LATE,0,0,0,outdoor,5000")
    (tmp / "est.tum").write_text("\n".join(tum) + "\n")
    (tmp / "cp.csv").write_text("\n".join(cps) + "\n")
    return lever


class CheckpointTests(unittest.TestCase):
    def test_lever_arm_interpolation_and_missed(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            lever = write_case(tmp)
            cps = ec.read_checkpoints(tmp / "cp.csv")
            est = ec.read_estimate(tmp / "est.tum", "tum", ORIGIN, 32, 48.0, lever)
            r = ec.evaluate(est, cps)
            self.assertEqual(r["matched"], 5)
            self.assertEqual(r["missed"], ["LATE"])
            self.assertLess(r["error_3d"]["max"], 1e-3)
            self.assertEqual(set(r["by_env"]), {"indoor", "outdoor"})
            # without the lever arm the error is the lever length
            est0 = ec.read_estimate(tmp / "est.tum", "tum", ORIGIN, 32, 48.0, (0.0, 0.0, 0.0))
            r0 = ec.evaluate(est0, cps)
            self.assertAlmostEqual(r0["error_3d"]["rmse"], math.sqrt(sum(v * v for v in lever)), places=3)
            self.assertAlmostEqual(r0["vertical_bias_m"], 0.3, places=3)

    def test_lla_status_filter_and_cli(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            lines = ["# timestamp lat lon alt status"]
            cps = ["point_id,easting,northing,height,timestamp"]
            for i in range(50):
                t = 10.0 + i * 0.1
                lat, lon, h = geodesy.enu_to_lla(i * 0.1, 0.0, 0.0, ORIGIN)
                good = i < 25
                if not good:
                    lat += 5.0 / 111000.0  # 5 m north while degraded
                lines.append(f"{t:.1f} {lat:.10f} {lon:.10f} {h:.4f} {4 if good else 2}")
                if i in (10, 40):
                    e, n = geodesy.lla_to_utm(*geodesy.enu_to_lla(i * 0.1, 0.0, 0.0, ORIGIN)[:2], 32)
                    cps.append(f"C{i},{e:.4f},{n:.4f},{h:.4f},{t}")
            (tmp / "g.lla").write_text("\n".join(lines) + "\n")
            (tmp / "c.csv").write_text("\n".join(cps) + "\n")
            est = ec.read_estimate(tmp / "g.lla", "lla", None, 32, 0.0, (0.0, 0.0, 0.0))
            r = ec.evaluate(est, ec.read_checkpoints(tmp / "c.csv"))
            self.assertEqual(r["by_status"]["4"]["n"], 1)
            self.assertAlmostEqual(r["by_status"]["2"]["rmse_horizontal"], 5.0, delta=0.05)
            self.assertEqual(ec.evaluate(est, ec.read_checkpoints(tmp / "c.csv"), max_dt=0.5, min_status=4)["matched"], 1)
            out = tmp / "out"
            subprocess.run([sys.executable, str(REPO / "scripts" / "eval_checkpoints.py"), str(tmp / "g.lla"),
                            str(tmp / "c.csv"), "--format", "lla", "--utm-zone", "32", "--out", str(out)],
                           check=True, capture_output=True)
            metrics = json.loads((out / "metrics.json").read_text())
            self.assertEqual(metrics["matched"], 2)
            self.assertTrue((out / "report.md").exists() and (out / "checkpoints.csv").exists())


class AnchorTests(unittest.TestCase):
    def test_anchor_recovers_unreferenced_odometry_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            base_lever, ant_lever = (-0.07, -0.02, -0.17), (0.02, -0.02, 0.09)
            yaw0, off = math.radians(40.0), (12.0, -7.0, 0.5)  # odometry frame vs ENU
            qf = (0.0, 0.0, math.sin(yaw0 / 2), math.cos(yaw0 / 2))
            tum, fixes = [], ["# timestamp lat lon alt status"]
            cps = ["point_id,easting,northing,height,timestamp"]
            for i in range(401):
                t = 100.0 + i * 0.1
                a = i * 0.01
                p = (20.0 * math.sin(a), 15.0 * (1 - math.cos(a)), 0.2 * a)  # true ENU body position
                yaw = math.atan2(15.0 * math.sin(a), 20.0 * math.cos(a))
                q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
                # odometry pose = inverse frame transform of the true pose
                inv = (0.0, 0.0, -qf[2], qf[3])
                po = ec.qrot(inv, tuple(p[k] - off[k] for k in range(3)))
                qo = (0.0, 0.0, math.sin((yaw - yaw0) / 2), math.cos((yaw - yaw0) / 2))
                tum.append(f"{t:.1f} {po[0]} {po[1]} {po[2]} {qo[0]} {qo[1]} {qo[2]} {qo[3]}")
                if i <= 150:  # GNSS only at the start
                    d = ec.qrot(q, ant_lever)
                    lat, lon, h = geodesy.enu_to_lla(p[0] + d[0], p[1] + d[1], p[2] + d[2], ORIGIN)
                    fixes.append(f"{t:.1f} {lat:.11f} {lon:.11f} {h:.5f} 0")
                if i % 50 == 25:
                    d = ec.qrot(q, base_lever)
                    lat, lon, h = geodesy.enu_to_lla(p[0] + d[0], p[1] + d[1], p[2] + d[2], ORIGIN)
                    e, n = geodesy.lla_to_utm(lat, lon, 32)
                    cps.append(f"C{i},{e:.4f},{n:.4f},{h:.4f},{t:.1f}")
            (tmp / "odo.tum").write_text("\n".join(tum) + "\n")
            (tmp / "gnss.lla").write_text("\n".join(fixes) + "\n")
            (tmp / "cp.csv").write_text("\n".join(cps) + "\n")
            out = tmp / "out"
            subprocess.run([sys.executable, str(REPO / "scripts" / "eval_checkpoints.py"), str(tmp / "odo.tum"),
                            str(tmp / "cp.csv"), "--origin", *map(str, ORIGIN), "--utm-zone", "32",
                            "--lever", *map(str, base_lever), "--anchor", str(tmp / "gnss.lla"),
                            "--anchor-lever", *map(str, ant_lever), "--out", str(out)], check=True, capture_output=True)
            m = json.loads((out / "metrics.json").read_text())
            self.assertEqual(m["matched"], 8)
            self.assertEqual(m["anchor"]["fixes_used"], 151)
            self.assertAlmostEqual(m["anchor"]["yaw_deg"], 40.0, delta=0.01)
            self.assertLess(m["error_3d"]["max"], 0.002)


class BagToLlaTests(unittest.TestCase):
    def test_navsatfix_lla_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            bag = Path(tmp) / "b.mcap"
            msgs = [(0, 1_000_000_000 + i * 100_000_000, navsatfix(1_000_000_000 + i * 100_000_000, 0 if i % 2 else -1,
                                                                    ORIGIN[0] + i * 1e-6, ORIGIN[1], ORIGIN[2]))
                    for i in range(6)]
            write_mcap(bag, [("/fix", "sensor_msgs/msg/NavSatFix")], msgs)
            fixes, info = bag_to_tum.extract(bag, "/fix", fmt="lla")
            self.assertEqual(len(fixes), 3)
            self.assertEqual(info["skipped_no_fix"], 3)
            self.assertAlmostEqual(fixes[0][1], ORIGIN[0] + 1e-6, places=10)
            self.assertEqual(fixes[0][4], 0)
            everything, _ = bag_to_tum.extract(bag, "/fix", fmt="lla", min_status=-1)
            self.assertEqual(len(everything), 6)
            enu, _ = bag_to_tum.extract(bag, "/fix", origin=ORIGIN, min_status=-1)
            self.assertAlmostEqual(enu[5][2], geodesy.lla_to_enu(ORIGIN[0] + 5e-6, ORIGIN[1], ORIGIN[2], ORIGIN)[1], places=6)


if __name__ == "__main__":
    unittest.main()
