# Datasets

While there is no LocaBox hardware (D-0012), real-data work uses public
datasets. This file lists the candidates, the one in use, and how it maps to
LocaBox topics and frames.

## Selection Criteria

- Livox Mid-360 class LiDAR with its built-in IMU
- GNSS fixes in the bag, ideally with RTK and with degraded segments
- independent ground truth (survey, total station, or post-processed GNSS/INS)
- direct download without a cloud-drive client, and a license that allows
  sharing results

## Candidates

| Dataset | Sensors | Ground truth | Download | License | Status |
| --- | --- | --- | --- | --- | --- |
| [RTK-SLAM](https://rtk-slam-dataset.github.io/) (Univ. Stuttgart, 2026) | Mid-360 + IMU, UM980 RTK GNSS, camera; PPS synced | total-station checkpoints, < 1 cm | Hugging Face, ROS 1 / ROS 2 `.db3` | CC BY 4.0 | in use (E-0002) |
| [M3DGR](https://github.com/sjtuyinjie/M3DGR) | Mid-360, Avia, cameras, wheel odom, raw u-blox GNSS | RTK / mocap per sequence | OneDrive, Alipan; ROS 1 | MIT | later: raw GNSS, no NavSatFix |
| [i2Nav-Robot](https://github.com/i2Nav-WHU/i2Nav-Robot) | Mid-360, AT128, ZED-F9P and NovAtel fixes, ADIS16465, wheels | post-processed GNSS/INS, TUM | Baidu, OneDrive; ROS 1; ~450 GB | GPLv3, academic only | later: has a ZED-F9P like LocaBox |

## RTK-SLAM

Four sequences: Stadtgarten 1 and 2 (park, trees, 40 to 54% RTK fixed) and
Construction Hall 1 and 2 (outdoor and indoor, 23 to 25% RTK fixed). A ROS 2
sequence is 10.5 to 17 GB.

Download one sequence (no account needed):

```bash
base=https://huggingface.co/datasets/Willyzw/rtk-slam-dataset/resolve/main/ros2
mkdir -p data/rtk-slam/construction_seq2 && cd data/rtk-slam/construction_seq2
curl -L -O $base/construction_seq2/metadata.yaml
curl -L -C - -O $base/construction_seq2/construction_seq2.db3
```

Checkpoints, RTK logs, calibration, and published baseline trajectories are in
[Willyzw/rtk-slam-eval](https://github.com/Willyzw/rtk-slam-eval)
(`ground_truth/<seq>.csv`, `data/<seq>/rtk.txt`, `calib/calib.yaml`,
`trajectories/<method>/<seq>/`). LocaBox reads these files as data and
evaluates them with its own scripts.

Topic mapping (use `ros2 bag play --remap` when a node expects LocaBox names):

| RTK-SLAM topic | Type | LocaBox topic |
| --- | --- | --- |
| `/livox/points` | `sensor_msgs/PointCloud2` | `/locabox/sensors/lidar/points` |
| `/livox/lidar` | `livox_ros_driver/CustomMsg` | (driver-native, not mapped) |
| `/livox/imu` | `sensor_msgs/Imu` | `/locabox/sensors/imu` |
| `/gnss/fix` | `sensor_msgs/NavSatFix` | `/locabox/sensors/gnss/fix` |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | not used yet |

Frames and conventions (from `calib/calib.yaml` and the checks in E-0002):

- IMU is the body frame. LiDAR is at (−0.011, −0.023, 0.044) m from the IMU
  with identity rotation.
- GNSS antenna phase center: (0.023, −0.023, 0.090) m from the IMU.
  Base center (the checkpoint reference): (−0.073, −0.023, −0.172) m.
  The antenna is 0.262 m above the base center.
- Checkpoints are UTM zone 32 (ETRS89). Heights are not ellipsoidal:
  subtract 48.22 m from ellipsoidal heights. With the 0.262 m lever arm this
  reproduces the dataset's own corrections (48.5 m for raw GNSS, 48.22 m for
  base-center SLAM output).
- Bag storage time equals the header stamp, so transport latency is not visible.
- `/gnss/fix` uses `STATUS_FIX` (0) only for RTK fixed. Float, DGPS, and single
  point are published as `STATUS_NO_FIX` (−1) with a position. `rtk.txt` keeps
  the receiver fix type (4 fixed, 5 float, 2 DGPS, 1 single).

Evaluate the RTK log and a published SLAM trajectory:

```bash
E=path/to/rtk-slam-eval; s=construction_seq2
python3 scripts/eval_checkpoints.py $E/data/$s/rtk.txt $E/ground_truth/$s.csv \
  --format lla --utm-zone 32 --height-offset 48.22 --lever 0 0 -0.262 \
  --out benchmarks/runs/rtk-slam-$s-rtk
python3 scripts/eval_checkpoints.py $E/trajectories/fast_lio_sam/$s/traj_offline.txt $E/ground_truth/$s.csv \
  --origin $(python3 -c "import json;print(*json.load(open('$E/trajectories/fast_lio_sam/$s/enu_origin.json')))") \
  --utm-zone 32 --height-offset 48.22 --out benchmarks/runs/rtk-slam-$s-fast-lio-sam
```

GNSS straight from the bag:

```bash
python3 scripts/audit_rosbag_timing.py data/rtk-slam/construction_seq2 --max-gap-ms 250
python3 scripts/bag_to_tum.py data/rtk-slam/construction_seq2 --topic /gnss/fix --format lla --out gnss.lla
python3 scripts/eval_checkpoints.py gnss.lla $E/ground_truth/construction_seq2.csv \
  --format lla --utm-zone 32 --height-offset 48.22 --lever 0 0 -0.262
```

Odometry baselines on this dataset: `docs/lio-baseline.md`.

Cite the dataset paper when publishing results: W. Zhang et al., "An RTK-SLAM
Dataset for Absolute Accuracy Evaluation in GNSS-Degraded Environments",
arXiv:2604.07151.
