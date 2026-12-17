#!/usr/bin/env python3
"""Read ROS 2 bags without ROS: rosbag2 SQLite (.db3) and MCAP (.mcap).

Standard library only. MCAP support covers unchunked files and uncompressed
chunks. Also contains a small CDR reader and decoders for the pose-like
messages LocaBox evaluates (Odometry, PoseStamped, PoseWithCovarianceStamped,
NavSatFix) and a PointCloud2 decoder that returns the raw point buffer.
"""

from __future__ import annotations

import sqlite3
import struct
from contextlib import closing
from pathlib import Path
from typing import Iterator, NamedTuple

BAG_SUFFIXES = (".db3", ".mcap")
MCAP_MAGIC = b"\x89MCAP0\r\n"
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_CHUNK = 0x06
OP_DATA_END = 0x0F


class BagMessage(NamedTuple):
    topic: str
    type: str
    log_time: int  # storage (receive) time, ns
    data: bytes  # CDR payload including the 4-byte encapsulation header


def find_bag_files(input_path: Path) -> list[Path]:
    if input_path.is_file() and input_path.suffix in BAG_SUFFIXES:
        return [input_path]
    if input_path.is_dir():
        return sorted(p for p in input_path.rglob("*") if p.suffix in BAG_SUFFIXES)
    return []


# ---------------------------------------------------------------- MCAP

def _string(buf: bytes, offset: int) -> tuple[str, int]:
    (length,) = struct.unpack_from("<I", buf, offset)
    start = offset + 4
    return buf[start : start + length].decode("utf-8"), start + length


def _records(buf: bytes, offset: int, end: int):
    while offset + 9 <= end:
        opcode = buf[offset]
        (length,) = struct.unpack_from("<Q", buf, offset + 1)
        start = offset + 9
        if start + length > end:
            raise RuntimeError("truncated MCAP record")
        yield opcode, start, start + length
        offset = start + length


def iter_mcap(path: Path, with_data: bool = True) -> Iterator[BagMessage]:
    """Yield every message in the MCAP data section, in file order."""
    buf = path.read_bytes()
    if not buf.startswith(MCAP_MAGIC):
        raise RuntimeError(f"{path}: not an MCAP file")
    schemas: dict[int, str] = {}
    channels: dict[int, tuple[str, int]] = {}

    def walk(data: bytes, offset: int, end: int, top_level: bool):
        for opcode, start, stop in _records(data, offset, end):
            if opcode == OP_SCHEMA:
                (schema_id,) = struct.unpack_from("<H", data, start)
                schemas[schema_id], _ = _string(data, start + 2)
            elif opcode == OP_CHANNEL:
                channel_id, schema_id = struct.unpack_from("<HH", data, start)
                topic, _ = _string(data, start + 4)
                channels[channel_id] = (topic, schema_id)
            elif opcode == OP_MESSAGE:
                channel_id, _sequence, log_time = struct.unpack_from("<HIQ", data, start)
                topic, schema_id = channels.get(channel_id, (f"<channel_id:{channel_id}>", 0))
                payload = bytes(data[start + 22 : stop]) if with_data else b""
                yield BagMessage(topic, schemas.get(schema_id, ""), log_time, payload)
            elif opcode == OP_CHUNK and top_level:
                compression, pos = _string(data, start + 28)
                if compression:
                    raise RuntimeError(
                        f"{path}: MCAP chunk compression '{compression}' is not supported; "
                        "record without compression or decompress the bag first"
                    )
                (records_length,) = struct.unpack_from("<Q", data, pos)
                yield from walk(data, pos + 8, pos + 8 + records_length, False)
            elif opcode == OP_DATA_END and top_level:
                return

    yield from walk(buf, len(MCAP_MAGIC), len(buf), True)


# ---------------------------------------------------------------- SQLite

def iter_sqlite(path: Path, with_data: bool = True) -> Iterator[BagMessage]:
    uri = f"file:{path}?mode=ro"
    try:
        with closing(sqlite3.connect(uri, uri=True)) as connection:
            topics = {
                int(topic_id): (str(name), str(msg_type))
                for topic_id, name, msg_type in connection.execute("SELECT id, name, type FROM topics")
            }
            column = "data" if with_data else "NULL"
            rows = connection.execute(f"SELECT topic_id, timestamp, {column} FROM messages ORDER BY id")
            for topic_id, timestamp, data in rows:
                name, msg_type = topics.get(int(topic_id), (f"<topic_id:{topic_id}>", ""))
                yield BagMessage(name, msg_type, int(timestamp), bytes(data) if data is not None else b"")
    except sqlite3.Error as exc:
        raise RuntimeError(f"{path}: failed to read rosbag2 SQLite storage: {exc}") from exc


def iter_messages(input_path: Path, topics: set[str] | None = None, with_data: bool = True) -> Iterator[BagMessage]:
    files = find_bag_files(input_path)
    if not files:
        raise RuntimeError(f"no rosbag2 .db3 or .mcap files found under {input_path}")
    for path in files:
        reader = iter_mcap if path.suffix == ".mcap" else iter_sqlite
        for message in reader(path, with_data):
            if topics is None or message.topic in topics:
                yield message


# ---------------------------------------------------------------- CDR

class Cdr:
    """Little-endian XCDR1 reader. Alignment is relative to the payload after the 4-byte header."""

    def __init__(self, data: bytes):
        if len(data) < 4 or data[1] != 1:
            raise RuntimeError("only little-endian CDR payloads are supported")
        self.data = data
        self.offset = 4

    def _align(self, size: int) -> None:
        rem = (self.offset - 4) % size
        if rem:
            self.offset += size - rem

    def _read(self, fmt: str, size: int):
        self._align(size)
        (value,) = struct.unpack_from("<" + fmt, self.data, self.offset)
        self.offset += size
        return value

    def i8(self) -> int:
        return self._read("b", 1)

    def u8(self) -> int:
        return self._read("B", 1)

    def u16(self) -> int:
        return self._read("H", 2)

    def i32(self) -> int:
        return self._read("i", 4)

    def u32(self) -> int:
        return self._read("I", 4)

    def f64(self) -> float:
        return self._read("d", 8)

    def string(self) -> str:
        length = self.u32()
        raw = self.data[self.offset : self.offset + length]
        self.offset += length
        return raw.rstrip(b"\x00").decode("utf-8")

    def header(self) -> tuple[int, str]:
        sec = self.i32()
        nanosec = self.u32()
        return sec * 1_000_000_000 + nanosec, self.string()

    def pose(self) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        position = (self.f64(), self.f64(), self.f64())
        orientation = (self.f64(), self.f64(), self.f64(), self.f64())
        return position, orientation


class Pose(NamedTuple):
    stamp: int  # header stamp, ns
    frame_id: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float] | None  # x y z w, None when unknown


class Fix(NamedTuple):
    stamp: int
    frame_id: str
    status: int
    latitude: float
    longitude: float
    altitude: float


POSE_TYPES = {
    "nav_msgs/msg/Odometry",
    "geometry_msgs/msg/PoseStamped",
    "geometry_msgs/msg/PoseWithCovarianceStamped",
}
FIX_TYPE = "sensor_msgs/msg/NavSatFix"


def decode_pose(msg_type: str, data: bytes) -> Pose:
    cdr = Cdr(data)
    stamp, frame = cdr.header()
    if msg_type == "nav_msgs/msg/Odometry":
        cdr.string()  # child_frame_id
    elif msg_type not in POSE_TYPES:
        raise RuntimeError(f"unsupported pose message type: {msg_type}")
    position, orientation = cdr.pose()
    return Pose(stamp, frame, position, orientation)


def decode_navsatfix(data: bytes) -> Fix:
    cdr = Cdr(data)
    stamp, frame = cdr.header()
    status = cdr.i8()
    cdr.u16()  # service
    return Fix(stamp, frame, status, cdr.f64(), cdr.f64(), cdr.f64())


class Cloud(NamedTuple):
    stamp: int
    frame_id: str
    width: int
    height: int
    fields: dict[str, tuple[int, int]]  # name -> (byte offset, PointField datatype)
    point_step: int
    data: bytes  # width * height * point_step bytes, little-endian


def decode_pointcloud2(data: bytes) -> Cloud:
    """Decode a sensor_msgs/PointCloud2. Use numpy on Cloud.data to read the fields."""
    cdr = Cdr(data)
    stamp, frame = cdr.header()
    height, width = cdr.u32(), cdr.u32()
    fields = {}
    for _ in range(cdr.u32()):
        name = cdr.string()
        offset = cdr.u32()
        datatype = cdr.u8()
        cdr.u32()  # count
        fields[name] = (offset, datatype)
    if cdr.u8():
        raise RuntimeError("big-endian point clouds are not supported")
    point_step = cdr.u32()
    cdr.u32()  # row_step
    length = cdr.u32()
    payload = cdr.data[cdr.offset : cdr.offset + length]
    return Cloud(stamp, frame, width, height, fields, point_step, payload)
