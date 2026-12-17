#!/usr/bin/env python3
"""Merge a recorded odometry bag and a GNSS fix list into one replay bag.

Used to test the ROS 2 fusion node (ros2/locabox_fusion) offline without rerunning
LIO. Messages are written in header-stamp order, so `ros2 bag play` feeds the node
odometry and fixes interleaved the way they were measured.

Usage (needs ROS 2 Python, e.g. /usr/bin/python3.12 on Jazzy):
  python3 scripts/make_fusion_replay_bag.py <odom_bag> <fixes.lla> <out_bag> \
      [--odom-topic /Odometry] [--fix-topic /gnss/fix]

<fixes.lla> is the "t lat lon alt status" file written by bag_to_tum.py --format lla.
"""

import argparse

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import NavSatFix


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("odom_bag")
    ap.add_argument("fixes")
    ap.add_argument("out_bag")
    ap.add_argument("--odom-topic", default="/Odometry")
    ap.add_argument("--fix-topic", default="/gnss/fix")
    ap.add_argument("--fix-frame", default="gnss")
    args = ap.parse_args()

    msgs = []
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.odom_bag, storage_id=""), rosbag2_py.ConverterOptions("cdr", "cdr"))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == args.odom_topic:
            msgs.append((stamp_ns(deserialize_message(data, Odometry).header.stamp), args.odom_topic, data))
    n_odom = len(msgs)

    for line in open(args.fixes):
        if not line.strip() or line.startswith("#"):
            continue
        ts, lat, lon, alt, status = line.split()[:5]
        sec, _, frac = ts.partition(".")
        m = NavSatFix()
        m.header.stamp.sec, m.header.stamp.nanosec = int(sec), int(frac.ljust(9, "0")[:9])
        m.header.frame_id = args.fix_frame
        m.latitude, m.longitude, m.altitude = float(lat), float(lon), float(alt)
        m.status.status = int(status)
        msgs.append((stamp_ns(m.header.stamp), args.fix_topic, serialize_message(m)))
    msgs.sort(key=lambda x: x[0])

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=args.out_bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    for i, (name, typ) in enumerate([(args.odom_topic, "nav_msgs/msg/Odometry"), (args.fix_topic, "sensor_msgs/msg/NavSatFix")]):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format="cdr"))
    for t, name, data in msgs:
        writer.write(name, data, t)
    print(f"wrote {n_odom} odometry + {len(msgs) - n_odom} fixes to {args.out_bag}")


if __name__ == "__main__":
    main()
