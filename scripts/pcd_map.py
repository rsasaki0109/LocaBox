#!/usr/bin/env python3
"""Point cloud map helpers shared by build_map.py and localize_on_map.py.

Needs numpy. Covers binary PCD read/write, voxel downsampling, pose matrices
and reading PointCloud2 scans from a bag (via bag_io).
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Iterator

import numpy as np

from bag_io import decode_pointcloud2, iter_messages

FLOAT32 = 7  # sensor_msgs/PointField datatype


def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(r: np.ndarray) -> tuple[float, float, float, float]:
    """Rotation matrix -> (x, y, z, w), w >= 0."""
    m = r
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = (0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = ((m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s)
    q = np.array(q)
    q /= np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return tuple(float(v) for v in q)


def pose_matrix(p, q) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = quat_to_matrix(q)
    t[:3, 3] = p
    return t


def rot_z(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def transform(t: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return pts @ t[:3, :3].T + t[:3, 3]


def voxel_downsample(pts: np.ndarray, voxel: float) -> np.ndarray:
    """Centroid of the points in each voxel."""
    if len(pts) == 0:
        return pts
    keys = np.floor(pts / voxel).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    out = np.zeros((len(counts), 3))
    np.add.at(out, inverse, pts)
    return out / counts[:, None]


def range_filter(pts: np.ndarray, min_range: float, max_range: float) -> np.ndarray:
    r = np.linalg.norm(pts, axis=1)
    return pts[(r >= min_range) & (r <= max_range)]


def cloud_xyz(cloud) -> np.ndarray:
    for name in "xyz":
        if name not in cloud.fields or cloud.fields[name][1] != FLOAT32:
            raise RuntimeError(f"point cloud needs float32 x, y, z fields, got {cloud.fields}")
    n = cloud.width * cloud.height
    raw = np.frombuffer(cloud.data, dtype=np.uint8, count=n * cloud.point_step).reshape(n, cloud.point_step)
    cols = [raw[:, cloud.fields[c][0]: cloud.fields[c][0] + 4].copy().view("<f4").reshape(-1) for c in "xyz"]
    pts = np.stack(cols, axis=1).astype(np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


def iter_scans(bag: Path, topic: str) -> Iterator[tuple[float, np.ndarray]]:
    """(header stamp in s, Nx3 points in the cloud's frame) for each message on topic."""
    for msg in iter_messages(bag, {topic}):
        cloud = decode_pointcloud2(msg.data)
        yield cloud.stamp * 1e-9, cloud_xyz(cloud)


def write_pcd(path: Path, pts: np.ndarray) -> None:
    pts = np.ascontiguousarray(pts, dtype="<f4")
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n"
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(pts.tobytes())


def read_pcd(path: Path) -> np.ndarray:
    """Binary or ASCII PCD with float32 x y z (other fields ignored)."""
    data = Path(path).read_bytes()
    header, offset = {}, 0
    while True:
        end = data.index(b"\n", offset)
        line = data[offset:end].decode("ascii").strip()
        offset = end + 1
        if not line or line.startswith("#"):
            continue
        key, *vals = line.split()
        header[key.upper()] = vals
        if key.upper() == "DATA":
            break
    fields, sizes, types = header["FIELDS"], [int(s) for s in header["SIZE"]], header["TYPE"]
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
    n = int(header["POINTS"][0])
    idx = [fields.index(c) for c in "xyz"]
    if header["DATA"][0] == "ascii":
        rows = np.loadtxt(data[offset:].decode("ascii").splitlines(), ndmin=2)
        col = np.cumsum([0] + counts)[:-1]
        return rows[:, [col[i] for i in idx]].astype(np.float64)
    if header["DATA"][0] != "binary":
        raise RuntimeError(f"unsupported PCD DATA {header['DATA'][0]}")
    dtype = np.dtype([(f"f{i}", f"<{t.lower()}{s}", (c,)) if c > 1 else (f"f{i}", f"<{t.lower()}{s}")
                      for i, (t, s, c) in enumerate(zip(types, sizes, counts))])
    arr = np.frombuffer(data, dtype=dtype, count=n, offset=offset)
    return np.stack([arr[f"f{i}"] for i in idx], axis=1).astype(np.float64)


def read_map_meta(pcd: Path) -> dict:
    meta = Path(pcd).with_suffix(".json")
    return json.loads(meta.read_text()) if meta.exists() else {}
