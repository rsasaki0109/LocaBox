#!/usr/bin/env python3
"""Audit ROS 2 bag storage timestamps without decoding message payloads.

This reads rosbag2 SQLite `.db3` files and MCAP `.mcap` files directly and
reports per-topic timing statistics based on the storage timestamp: the SQLite
`messages.timestamp` column or the MCAP message `log_time`. That timestamp is
the time the recorder received the message, not necessarily the original
sensor header timestamp.

MCAP support uses only the standard library. It reads uncompressed chunks and
unchunked files; record bags without chunk compression to audit them here.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sqlite3
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any


NS_PER_SEC = 1_000_000_000
NS_PER_MS = 1_000_000


@dataclass
class TopicStats:
    name: str
    count: int = 0
    first_ns: int | None = None
    last_ns: int | None = None
    prev_ns: int | None = None
    nonmonotonic_count: int = 0
    interval_count: int = 0
    interval_min_ns: int | None = None
    interval_max_ns: int | None = None
    interval_mean_ns: float = 0.0
    interval_m2_ns: float = 0.0
    gaps_over_threshold: int = 0

    def observe(self, timestamp_ns: int, max_gap_ns: int | None) -> None:
        if self.count == 0:
            self.first_ns = timestamp_ns
        elif self.prev_ns is not None:
            delta_ns = timestamp_ns - self.prev_ns
            if delta_ns < 0:
                self.nonmonotonic_count += 1
            else:
                self._observe_interval(delta_ns)
                if max_gap_ns is not None and delta_ns > max_gap_ns:
                    self.gaps_over_threshold += 1

        self.count += 1
        self.last_ns = timestamp_ns
        self.prev_ns = timestamp_ns

    def _observe_interval(self, delta_ns: int) -> None:
        self.interval_count += 1
        self.interval_min_ns = (
            delta_ns
            if self.interval_min_ns is None
            else min(self.interval_min_ns, delta_ns)
        )
        self.interval_max_ns = (
            delta_ns
            if self.interval_max_ns is None
            else max(self.interval_max_ns, delta_ns)
        )

        diff = delta_ns - self.interval_mean_ns
        self.interval_mean_ns += diff / self.interval_count
        diff2 = delta_ns - self.interval_mean_ns
        self.interval_m2_ns += diff * diff2

    def as_dict(self) -> dict[str, Any]:
        duration_ns = (
            None
            if self.first_ns is None or self.last_ns is None
            else max(0, self.last_ns - self.first_ns)
        )
        duration_s = None if duration_ns is None else duration_ns / NS_PER_SEC
        rate_hz = None
        if duration_s and duration_s > 0 and self.count > 1:
            rate_hz = (self.count - 1) / duration_s

        interval_std_ns = None
        if self.interval_count > 1:
            interval_std_ns = math.sqrt(self.interval_m2_ns / (self.interval_count - 1))

        return {
            "topic": self.name,
            "count": self.count,
            "first_ns": self.first_ns,
            "last_ns": self.last_ns,
            "duration_s": duration_s,
            "rate_hz": rate_hz,
            "gap_mean_ms": ns_to_ms(self.interval_mean_ns)
            if self.interval_count
            else None,
            "gap_std_ms": ns_to_ms(interval_std_ns)
            if interval_std_ns is not None
            else None,
            "gap_min_ms": ns_to_ms(self.interval_min_ns)
            if self.interval_min_ns is not None
            else None,
            "gap_max_ms": ns_to_ms(self.interval_max_ns)
            if self.interval_max_ns is not None
            else None,
            "nonmonotonic_count": self.nonmonotonic_count,
            "gaps_over_threshold": self.gaps_over_threshold,
        }


def ns_to_ms(value_ns: float | int | None) -> float | None:
    if value_ns is None:
        return None
    return value_ns / NS_PER_MS


BAG_SUFFIXES = (".db3", ".mcap")
MCAP_MAGIC = b"\x89MCAP0\r\n"
MCAP_OP_CHANNEL = 0x04
MCAP_OP_MESSAGE = 0x05
MCAP_OP_CHUNK = 0x06
MCAP_OP_DATA_END = 0x0F


def find_db_files(input_path: Path) -> list[Path]:
    if input_path.is_file() and input_path.suffix in BAG_SUFFIXES:
        return [input_path]
    if input_path.is_dir():
        return sorted(p for p in input_path.rglob("*") if p.suffix in BAG_SUFFIXES)
    return []


def _mcap_string(buf: bytes, offset: int) -> tuple[str, int]:
    (length,) = struct.unpack_from("<I", buf, offset)
    start = offset + 4
    return buf[start : start + length].decode("utf-8"), start + length


def _mcap_records(buf: bytes, offset: int, end: int):
    while offset + 9 <= end:
        opcode = buf[offset]
        (length,) = struct.unpack_from("<Q", buf, offset + 1)
        start = offset + 9
        if start + length > end:
            raise RuntimeError("truncated MCAP record")
        yield opcode, start, start + length
        offset = start + length


def iter_mcap_timestamps(path: Path):
    """Yield (topic, log_time_ns) for every message in the MCAP data section."""
    buf = path.read_bytes()
    if not buf.startswith(MCAP_MAGIC):
        raise RuntimeError(f"{path}: not an MCAP file")
    topics: dict[int, str] = {}

    def walk(data: bytes, offset: int, end: int, top_level: bool):
        for opcode, start, stop in _mcap_records(data, offset, end):
            if opcode == MCAP_OP_CHANNEL:
                (channel_id,) = struct.unpack_from("<H", data, start)
                topic, _ = _mcap_string(data, start + 4)
                topics[channel_id] = topic
            elif opcode == MCAP_OP_MESSAGE:
                channel_id, _sequence, log_time = struct.unpack_from("<HIQ", data, start)
                yield topics.get(channel_id, f"<channel_id:{channel_id}>"), log_time
            elif opcode == MCAP_OP_CHUNK and top_level:
                compression, pos = _mcap_string(data, start + 28)
                if compression:
                    raise RuntimeError(
                        f"{path}: MCAP chunk compression '{compression}' is not supported; "
                        "record without compression or decompress the bag first"
                    )
                (records_length,) = struct.unpack_from("<Q", data, pos)
                yield from walk(data, pos + 8, pos + 8 + records_length, False)
            elif opcode == MCAP_OP_DATA_END and top_level:
                return

    yield from walk(buf, len(MCAP_MAGIC), len(buf), True)


def read_topics(connection: sqlite3.Connection, db_path: Path) -> dict[int, str]:
    try:
        rows = connection.execute("SELECT id, name FROM topics").fetchall()
    except sqlite3.Error as exc:
        raise RuntimeError(f"{db_path}: failed to read topics table: {exc}") from exc
    return {int(topic_id): str(name) for topic_id, name in rows}


def audit(input_path: Path, max_gap_ms: float | None) -> dict[str, Any]:
    db_files = find_db_files(input_path)
    if not db_files:
        raise RuntimeError(f"no rosbag2 .db3 or .mcap files found under {input_path}")

    max_gap_ns = None if max_gap_ms is None else int(max_gap_ms * NS_PER_MS)
    stats: dict[str, TopicStats] = {}

    for db_path in db_files:
        if db_path.suffix == ".mcap":
            for topic_name, timestamp_ns in iter_mcap_timestamps(db_path):
                stats.setdefault(topic_name, TopicStats(topic_name)).observe(timestamp_ns, max_gap_ns)
            continue
        uri = f"file:{db_path}?mode=ro"
        try:
            with sqlite3.connect(uri, uri=True) as connection:
                topic_names = read_topics(connection, db_path)
                rows = connection.execute(
                    "SELECT topic_id, timestamp FROM messages ORDER BY id"
                )
                for topic_id, timestamp_ns in rows:
                    topic_name = topic_names.get(int(topic_id), f"<topic_id:{topic_id}>")
                    topic_stats = stats.setdefault(topic_name, TopicStats(topic_name))
                    topic_stats.observe(int(timestamp_ns), max_gap_ns)
        except sqlite3.Error as exc:
            raise RuntimeError(f"{db_path}: failed to read messages: {exc}") from exc

    return {
        "source": str(input_path),
        "database_files": [str(path) for path in db_files],
        "timestamp_source": "rosbag2 messages.timestamp storage time"
        if all(path.suffix == ".db3" for path in db_files)
        else "rosbag2 storage receive time (SQLite messages.timestamp / MCAP log_time)",
        "max_gap_ms": max_gap_ms,
        "topics": [stats[name].as_dict() for name in sorted(stats)],
    }


def write_json(path: Path, result: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "topic",
        "count",
        "duration_s",
        "rate_hz",
        "gap_mean_ms",
        "gap_std_ms",
        "gap_min_ms",
        "gap_max_ms",
        "nonmonotonic_count",
        "gaps_over_threshold",
    ]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field) for field in fieldnames})


def format_value(value: Any) -> str:
    if value is None:
        return "-"
    if isinstance(value, float):
        return f"{value:.3f}"
    return str(value)


def print_table(rows: list[dict[str, Any]]) -> None:
    columns = [
        "topic",
        "count",
        "duration_s",
        "rate_hz",
        "gap_mean_ms",
        "gap_std_ms",
        "gap_max_ms",
        "nonmonotonic_count",
        "gaps_over_threshold",
    ]
    table = [[format_value(row.get(column)) for column in columns] for row in rows]
    widths = [
        max(len(column), *(len(row[index]) for row in table)) if table else len(column)
        for index, column in enumerate(columns)
    ]

    header = " | ".join(column.ljust(widths[index]) for index, column in enumerate(columns))
    divider = "-+-".join("-" * width for width in widths)
    print(header)
    print(divider)
    for row in table:
        print(" | ".join(value.ljust(widths[index]) for index, value in enumerate(row)))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Audit rosbag2 SQLite storage timestamp quality."
    )
    parser.add_argument(
        "input",
        type=Path,
        help="Path to a rosbag2 directory or a single .db3 file.",
    )
    parser.add_argument(
        "--max-gap-ms",
        type=float,
        default=None,
        help="Count per-topic intervals larger than this threshold.",
    )
    parser.add_argument(
        "--json",
        type=Path,
        default=None,
        help="Optional path for machine-readable JSON output.",
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=None,
        help="Optional path for per-topic CSV output.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        result = audit(args.input, args.max_gap_ms)
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    rows = result["topics"]
    print(f"source: {result['source']}")
    print(f"timestamp source: {result['timestamp_source']}")
    print(f"database files: {len(result['database_files'])}")
    print()
    print_table(rows)

    if args.json:
        write_json(args.json, result)
    if args.csv:
        write_csv(args.csv, rows)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

