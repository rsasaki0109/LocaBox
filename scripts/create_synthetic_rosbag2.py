#!/usr/bin/env python3
"""Create a synthetic rosbag2-like SQLite bag for timing workflow tests.

The generated bag is intended for LocaBox timing and artifact dry runs. Message
payloads are empty bytes, so this is not a useful bag for ROS 2 replay or
algorithm development.
"""

from __future__ import annotations

import argparse
import json
import random
import shutil
import sqlite3
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path


NS_PER_SEC = 1_000_000_000
NS_PER_MS = 1_000_000


@dataclass(frozen=True)
class SyntheticTopic:
    name: str
    message_type: str
    rate_hz: float


DEFAULT_TOPICS = [
    SyntheticTopic("/locabox/sensors/gnss/fix", "sensor_msgs/msg/NavSatFix", 5.0),
    SyntheticTopic("/locabox/sensors/gnss/vel", "geometry_msgs/msg/TwistStamped", 5.0),
    SyntheticTopic("/locabox/sensors/imu", "sensor_msgs/msg/Imu", 100.0),
    SyntheticTopic(
        "/locabox/sensors/lidar/points",
        "sensor_msgs/msg/PointCloud2",
        10.0,
    ),
    SyntheticTopic("/locabox/sync/pps", "builtin_interfaces/msg/Time", 1.0),
    SyntheticTopic("/diagnostics", "diagnostic_msgs/msg/DiagnosticArray", 1.0),
    SyntheticTopic("/tf", "tf2_msgs/msg/TFMessage", 30.0),
]


def create_schema(connection: sqlite3.Connection) -> None:
    connection.execute(
        """
        CREATE TABLE topics(
            id INTEGER PRIMARY KEY,
            name TEXT NOT NULL,
            type TEXT NOT NULL,
            serialization_format TEXT NOT NULL,
            offered_qos_profiles TEXT NOT NULL
        )
        """
    )
    connection.execute(
        """
        CREATE TABLE messages(
            id INTEGER PRIMARY KEY,
            topic_id INTEGER NOT NULL,
            timestamp INTEGER NOT NULL,
            data BLOB NOT NULL
        )
        """
    )


def insert_topics(connection: sqlite3.Connection, topics: list[SyntheticTopic]) -> None:
    for topic_id, topic in enumerate(topics, start=1):
        connection.execute(
            "INSERT INTO topics VALUES(?, ?, ?, ?, ?)",
            (topic_id, topic.name, topic.message_type, "cdr", ""),
        )


def generate_timestamps(
    duration_s: float,
    rate_hz: float,
    jitter_ms: float,
    drop_probability: float,
    rng: random.Random,
) -> list[int]:
    if duration_s <= 0 or rate_hz <= 0:
        return []

    period_ns = int(NS_PER_SEC / rate_hz)
    jitter_ns = int(jitter_ms * NS_PER_MS)
    count = int(duration_s * rate_hz)
    timestamps: list[int] = []

    for index in range(count):
        if drop_probability > 0 and rng.random() < drop_probability:
            continue
        timestamp_ns = index * period_ns
        if jitter_ns:
            timestamp_ns += rng.randint(-jitter_ns, jitter_ns)
        timestamps.append(max(0, timestamp_ns))

    return sorted(timestamps)


def insert_messages(
    connection: sqlite3.Connection,
    topics: list[SyntheticTopic],
    duration_s: float,
    jitter_ms: float,
    drop_probability: float,
    seed: int,
) -> int:
    rng = random.Random(seed)
    rows: list[tuple[int, int, bytes]] = []
    for topic_id, topic in enumerate(topics, start=1):
        timestamps = generate_timestamps(
            duration_s,
            topic.rate_hz,
            jitter_ms,
            drop_probability,
            rng,
        )
        rows.extend((topic_id, timestamp_ns, b"") for timestamp_ns in timestamps)

    rows.sort(key=lambda row: row[1])
    for message_id, (topic_id, timestamp_ns, payload) in enumerate(rows, start=1):
        connection.execute(
            "INSERT INTO messages VALUES(?, ?, ?, ?)",
            (message_id, topic_id, timestamp_ns, payload),
        )
    return len(rows)


def write_metadata(
    output_dir: Path,
    db_name: str,
    topics: list[SyntheticTopic],
    message_count: int,
    duration_s: float,
) -> None:
    metadata = {
        "rosbag2_bagfile_information": {
            "version": 5,
            "storage_identifier": "sqlite3",
            "relative_file_paths": [db_name],
            "duration": {"nanoseconds": int(duration_s * NS_PER_SEC)},
            "starting_time": {"nanoseconds_since_epoch": 0},
            "message_count": message_count,
            "topics_with_message_count": [
                {
                    "topic_metadata": {
                        "name": topic.name,
                        "type": topic.message_type,
                        "serialization_format": "cdr",
                        "offered_qos_profiles": "",
                    },
                    "message_count": int(duration_s * topic.rate_hz),
                }
                for topic in topics
            ],
            "compression_format": "",
            "compression_mode": "",
            "files": [
                {
                    "path": db_name,
                    "starting_time": {"nanoseconds_since_epoch": 0},
                    "duration": {"nanoseconds": int(duration_s * NS_PER_SEC)},
                    "message_count": message_count,
                }
            ],
        }
    }
    # Keep this JSON-compatible subset readable without adding a YAML dependency.
    output_dir.joinpath("metadata.yaml").write_text(
        json.dumps(metadata, indent=2) + "\n",
        encoding="utf-8",
    )


def create_bag(
    output_dir: Path,
    duration_s: float,
    jitter_ms: float,
    drop_probability: float,
    seed: int,
    force: bool,
) -> None:
    if output_dir.exists():
        if not force:
            raise RuntimeError(f"output already exists: {output_dir}")
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True)

    db_name = f"{output_dir.name}.db3"
    db_path = output_dir / db_name

    with closing(sqlite3.connect(db_path)) as connection:
        create_schema(connection)
        insert_topics(connection, DEFAULT_TOPICS)
        message_count = insert_messages(
            connection,
            DEFAULT_TOPICS,
            duration_s,
            jitter_ms,
            drop_probability,
            seed,
        )
        connection.commit()

    write_metadata(output_dir, db_name, DEFAULT_TOPICS, message_count, duration_s)

    summary = {
        "output_dir": str(output_dir),
        "db_path": str(db_path),
        "duration_s": duration_s,
        "jitter_ms": jitter_ms,
        "drop_probability": drop_probability,
        "seed": seed,
        "topics": len(DEFAULT_TOPICS),
        "messages": message_count,
    }
    output_dir.joinpath("synthetic_summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Create a synthetic rosbag2-like bag for timing dry runs."
    )
    parser.add_argument("output", type=Path, help="Output bag directory.")
    parser.add_argument("--duration", type=float, default=30.0, help="Duration in seconds.")
    parser.add_argument("--jitter-ms", type=float, default=0.5, help="Timestamp jitter.")
    parser.add_argument(
        "--drop-probability",
        type=float,
        default=0.0,
        help="Per-message drop probability from 0.0 to 1.0.",
    )
    parser.add_argument("--seed", type=int, default=7, help="Random seed.")
    parser.add_argument("--force", action="store_true", help="Overwrite output directory.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not 0.0 <= args.drop_probability <= 1.0:
        raise SystemExit("error: --drop-probability must be between 0.0 and 1.0")
    try:
        create_bag(
            args.output,
            args.duration,
            args.jitter_ms,
            args.drop_probability,
            args.seed,
            args.force,
        )
    except RuntimeError as exc:
        raise SystemExit(f"error: {exc}") from exc

    print(f"created synthetic bag: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

