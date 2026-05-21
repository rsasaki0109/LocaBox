# Livox Mid-360S Bringup Plan

This is the first real sensor bringup plan for LocaBox.

## Goal

Record a stable one-minute rosbag from Livox Mid-360S and run the timing audit.

Success means:

- LiDAR driver starts repeatedly
- pointcloud topic is visible
- optional internal IMU topic is visible if exposed
- `ros2 bag record` captures the topics
- `scripts/audit_rosbag_timing.py` reports expected rates
- dataset notes are recorded

## Hardware Setup

```text
Livox Mid-360S
  |-- Ethernet --> laptop/mini PC
  |-- power
```

Use a fixed mount even for the first dry run. Do not hand-hold the sensor for
mapping data.

## Network Notes

Record these before capture:

- host Ethernet interface name
- host IP address
- LiDAR IP address
- driver config file
- firewall state
- link speed

## ROS 2 Topics

LocaBox canonical topics:

- `/locabox/sensors/lidar/points`
- `/locabox/sensors/lidar/imu`
- `/diagnostics`
- `/tf`
- `/tf_static`

If the driver publishes different topic names, either remap them in launch or
create a Mid-360S-specific topic file.

## First Recording

Check topics:

```bash
scripts/check_capture_topics.sh --topics configs/capture_topics_mid360s_v0.txt
```

Record:

```bash
scripts/record_capture_v0.sh \
  --topics configs/capture_topics_mid360s_v0.txt \
  --run-id mid360s-dry-run-001 \
  --duration 60
```

Audit:

```bash
python3 scripts/audit_rosbag_timing.py bags/mid360s-dry-run-001 \
  --max-gap-ms 200 \
  --json benchmarks/runs/mid360s-dry-run-001/metrics.json \
  --csv benchmarks/runs/mid360s-dry-run-001/timing.csv
```

## Expected Observations

Record:

- pointcloud rate
- maximum gap
- dropped or delayed frames
- CPU usage
- storage write rate
- LiDAR temperature if available
- driver warnings

## Do Not Tune Yet

Do not tune mapping parameters before confirming that the bag is stable. Bad
network setup or timestamp behavior can look like a mapping problem.

