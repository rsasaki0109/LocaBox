"""Tests for scripts/audit_rosbag_timing.py (standard library only).

Run: python3 -m unittest discover -s tests
"""

from __future__ import annotations

import io
import struct
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))

import audit_rosbag_timing as audit  # noqa: E402
import create_synthetic_rosbag2 as synth  # noqa: E402


def _record(opcode: int, body: bytes) -> bytes:
    return struct.pack("<BQ", opcode, len(body)) + body


def _string(text: str) -> bytes:
    data = text.encode()
    return struct.pack("<I", len(data)) + data


def _channel(channel_id: int, topic: str) -> bytes:
    body = struct.pack("<HH", channel_id, 1) + _string(topic) + _string("cdr") + struct.pack("<I", 0)
    return _record(0x04, body)


def _message(channel_id: int, seq: int, log_time: int) -> bytes:
    return _record(0x05, struct.pack("<HIQQ", channel_id, seq, log_time, log_time) + b"\x00\x01\x00\x00")


def write_mcap(path: Path, messages: list[tuple[str, int]], chunked: bool, compression: str = "") -> None:
    """Write a minimal MCAP file: header, channels, messages (optionally in one chunk), data end, footer."""
    topics = sorted({topic for topic, _ in messages})
    ids = {topic: i for i, topic in enumerate(topics)}
    data = b"".join(_channel(ids[t], t) for t in topics)
    data += b"".join(_message(ids[t], i, ts) for i, (t, ts) in enumerate(messages))
    out = io.BytesIO()
    out.write(audit.MCAP_MAGIC)
    out.write(_record(0x01, _string("ros2") + _string("test")))
    if chunked:
        times = [ts for _, ts in messages]
        body = struct.pack("<QQQI", min(times), max(times), len(data), 0) + _string(compression)
        body += struct.pack("<Q", len(data)) + data
        out.write(_record(0x06, body))
    else:
        out.write(data)
    out.write(_record(0x0F, struct.pack("<I", 0)))
    out.write(_record(0x02, struct.pack("<QQI", 0, 0, 0)))
    out.write(audit.MCAP_MAGIC)
    path.write_bytes(out.getvalue())


class AuditTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def topic(self, result: dict, name: str) -> dict:
        return next(row for row in result["topics"] if row["topic"] == name)

    def test_sqlite_synthetic_bag(self) -> None:
        bag = self.dir / "bag"
        synth.create_bag(bag, duration_s=10, jitter_ms=0.0, drop_probability=0.0, seed=1, force=False)
        result = audit.audit(bag, max_gap_ms=250)
        imu = self.topic(result, "/locabox/sensors/imu")
        self.assertEqual(imu["count"], 1000)
        self.assertAlmostEqual(imu["gap_mean_ms"], 10.0, places=6)
        self.assertEqual(self.topic(result, "/diagnostics")["gaps_over_threshold"], 9)
        self.assertEqual(result["timestamp_source"], "rosbag2 messages.timestamp storage time")

    def _mcap_case(self, chunked: bool) -> None:
        ms = 1_000_000
        msgs = [("/imu", i * 5 * ms) for i in range(200)]
        msgs += [("/gnss", i * 200 * ms) for i in range(5)] + [("/gnss", 2_000 * ms)]  # 1.2 s outage
        msgs.sort(key=lambda m: m[1])
        path = self.dir / ("chunked.mcap" if chunked else "flat.mcap")
        write_mcap(path, msgs, chunked=chunked)
        result = audit.audit(path, max_gap_ms=250)
        imu, gnss = self.topic(result, "/imu"), self.topic(result, "/gnss")
        self.assertEqual(imu["count"], 200)
        self.assertAlmostEqual(imu["rate_hz"], 200.0, places=6)
        self.assertEqual(gnss["count"], 6)
        self.assertEqual(gnss["gaps_over_threshold"], 1)
        self.assertAlmostEqual(gnss["gap_max_ms"], 1200.0, places=6)

    def test_mcap_unchunked(self) -> None:
        self._mcap_case(chunked=False)

    def test_mcap_chunked(self) -> None:
        self._mcap_case(chunked=True)

    def test_mcap_compressed_chunk_is_reported(self) -> None:
        path = self.dir / "zstd.mcap"
        write_mcap(path, [("/a", 0), ("/a", 1)], chunked=True, compression="zstd")
        with self.assertRaisesRegex(RuntimeError, "compression 'zstd'"):
            audit.audit(path, max_gap_ms=None)

    def test_directory_with_both_formats(self) -> None:
        synth.create_bag(self.dir / "sqlite", duration_s=2, jitter_ms=0.0, drop_probability=0.0, seed=1, force=False)
        write_mcap(self.dir / "extra.mcap", [("/extra", 0), ("/extra", 10_000_000)], chunked=True)
        result = audit.audit(self.dir, max_gap_ms=None)
        self.assertEqual(len(result["database_files"]), 2)
        self.assertEqual(self.topic(result, "/extra")["count"], 2)
        self.assertIn("MCAP log_time", result["timestamp_source"])


if __name__ == "__main__":
    unittest.main()
