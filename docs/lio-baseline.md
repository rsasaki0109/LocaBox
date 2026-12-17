# LiDAR-Inertial Odometry Baseline

The first odometry baseline is upstream
[FAST-LIO](https://github.com/hku-mars/FAST_LIO) (ROS 2 branch) with
almost no changes. It is the reference that LocaBox localization work has to
beat. Results are in `docs/experiments.md` (E-0003, E-0004).

Summary (RTK-SLAM, 3D RMSE at surveyed checkpoints, odometry aligned on the
first 60 s of RTK fixes, then no GNSS):

| Sequence | FAST-LIO | FAST-LIO-SAM with RTK (paper) |
| --- | --- | --- |
| Stadtgarten 1 | 1.506 m | 0.068 m |
| Stadtgarten 2 | 1.032 m | 0.099 m |
| Construction 1 | 0.264 m | 0.248 m |
| Construction 2 | 0.136 m | 0.373 m |

LIO alone is strong indoors and drifts in the open park. GNSS fusion
(`scripts/fuse_gnss_odom.py`, D-0013, E-0005) brings the mean over the four
sequences from 0.735 m to 0.195 m, online:

| Sequence | FAST-LIO + GNSS fusion | FAST-LIO-SAM online (paper) |
| --- | --- | --- |
| Stadtgarten 1 | 0.158 m | 0.162 m |
| Stadtgarten 2 | 0.239 m | 0.150 m |
| Construction 1 | 0.277 m | 0.256 m |
| Construction 2 | 0.106 m | 0.439 m |

## Setup (Ubuntu 24.04, ROS 2 Jazzy)

```bash
# ROS 2 Jazzy and build dependencies
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt-get update
sudo apt-get install -y ros-jazzy-ros-base ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-rosbag2-storage-default-plugins python3-colcon-common-extensions libeigen3-dev libpcl-dev

# workspace: Livox message definitions from this repository + FAST-LIO
mkdir -p ~/lio_ws/src && cd ~/lio_ws/src
cp -r /path/to/LocaBox/ros2/livox_ros_driver .
git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO
grep -rl livox_ros_driver2 src CMakeLists.txt package.xml | xargs sed -i 's/livox_ros_driver2/livox_ros_driver/g'
sed -i 's/-std=c++14/-std=c++17/g; s/CMAKE_CXX_STANDARD 14/CMAKE_CXX_STANDARD 17/' CMakeLists.txt
cd ~/lio_ws && source /opt/ros/jazzy/setup.bash && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Why the two patches:

- `ros2/livox_ros_driver` holds only the `CustomMsg` and `CustomPoint`
  definitions, under the package name that public Mid-360 bags use
  (`livox_ros_driver/msg/CustomMsg`). The full Livox driver needs the Livox SDK
  and is not needed for replay. Upstream FAST-LIO expects `livox_ros_driver2`,
  which has the same message layout.
- Jazzy's `rclcpp` needs C++17. Upstream FAST-LIO sets C++14.

Tested with FAST-LIO `cc3c9e8` (2026-10-25).

## Run On A Bag

```bash
scripts/run_lio_on_bag.sh --bag data/rtk-slam/construction_seq2 --ws ~/lio_ws \
  --config configs/fast_lio/mid360_rtkslam.yaml \
  --out benchmarks/runs/rtk-slam-construction_seq2-fast-lio
```

This plays the LiDAR and IMU topics in real time (`--rate 1.0`), records
`/Odometry`, and writes `trajectory.tum`. The pose is the IMU in FAST-LIO's
world frame, which is the IMU frame at start. It is not leveled and not
georeferenced.

If `python3` is not the Python that ROS was built for, set
`ROS_PYTHON=/usr/bin/python3.12`.

`configs/fast_lio/mid360_rtkslam.yaml` is upstream `mid360.yaml` with path, map,
scan, and PCD output turned off. The extrinsic is the Mid-360 datasheet value,
which matches the RTK-SLAM calibration.

## Evaluate

The odometry frame is arbitrary, so there are two honest numbers:

```bash
E=path/to/rtk-slam-eval; s=construction_seq2
origin=$(python3 -c "import json;print(*json.load(open('$E/trajectories/fast_lio_sam/$s/enu_origin.json')))")
run=benchmarks/runs/rtk-slam-$s-fast-lio

# shape only: SE3-aligned error at the checkpoints
python3 scripts/eval_checkpoints.py $run/trajectory.tum $E/ground_truth/$s.csv --origin $origin \
  --utm-zone 32 --height-offset 48.22 --lever -0.073 -0.023 -0.172

# GNSS initialization: align on the first 60 s of RTK fixes, then absolute error
python3 scripts/bag_to_tum.py data/rtk-slam/$s --topic /gnss/fix --format lla --out $run/gnss.lla
python3 scripts/eval_checkpoints.py $run/trajectory.tum $E/ground_truth/$s.csv --origin $origin \
  --utm-zone 32 --height-offset 48.22 --lever -0.073 -0.023 -0.172 \
  --anchor $run/gnss.lla --anchor-lever 0.023 -0.023 0.090 --anchor-until 60 --out $run/eval
```

`--lever` moves the IMU pose to the base center (the checkpoint reference).
`--anchor-lever` moves it to the GNSS antenna for the alignment.

## GNSS + LIO Fusion

`scripts/fuse_gnss_odom.py` fuses the odometry with GNSS fixes (D-0013). It is
causal: each output pose uses only earlier data.

```bash
python3 scripts/fuse_gnss_odom.py $run/trajectory.tum $run/gnss.lla --origin $origin \
  --antenna-lever 0.023 -0.023 0.090 --out $run/fused/fused.tum
python3 scripts/eval_checkpoints.py $run/fused/fused.tum $E/ground_truth/$s.csv --origin $origin \
  --utm-zone 32 --height-offset 48.22 --lever -0.073 -0.023 -0.172
```

Outputs: `fused.tum` (body pose in ENU around `--origin`), `fused.json`
(summary and parameters), and `fused_fixes.csv` (one row per tested fix:
innovation, predicted std, chi-square value, accepted). Read the CSV when a
result looks wrong. Both E-0005 design changes came from it.

To feed every fix regardless of receiver status, extract with
`bag_to_tum.py --format lla --min-status -1` and pass `--min-status -1`.

## ROS 2 Fusion Node

`ros2/locabox_fusion` runs the same filter (`GnssOdomFusion` in
`scripts/fuse_gnss_odom.py`, symlinked into the package) as an rclpy node.

| | |
| --- | --- |
| subscribes | `/Odometry` (`nav_msgs/Odometry`, any odometry frame), `/gnss/fix` (`sensor_msgs/NavSatFix`) |
| publishes | `/locabox/pose` (`PoseWithCovarianceStamped` in `map`, ENU around `origin`), `/locabox/diagnostics` at 1 Hz, TF `map` -> odometry frame (`camera_init` for FAST-LIO) |
| parameters | `ros2/locabox_fusion/config/rtk_slam.yaml`: topics, `origin` (empty: first fix), `antenna_lever`, `min_status`, filter settings |

The pose covariance is the uncertainty of the map -> odometry transform only.
It does not include odometry noise. Diagnostics report `tracking`,
`GNSS outage: odometry only` (no fix used for 5 s), or `waiting` (before
initialization), with the seconds since the last used fix and the frame std.

Build into the FAST-LIO workspace. Run colcon on the ROS Python, like the
`ros2` CLI:

```bash
ln -s $PWD/ros2/locabox_fusion ~/lio_ws/src/
cd ~/lio_ws && source /opt/ros/jazzy/setup.bash
/usr/bin/python3.12 -m colcon build --packages-select locabox_fusion
```

Live, run it next to FAST-LIO:

```bash
ros2 run locabox_fusion gnss_odom_fusion --ros-args \
  --params-file ros2/locabox_fusion/config/rtk_slam.yaml
```

Offline test without rerunning LIO: merge the recorded odometry bag and the
fixes into one replay bag, play it through the node, and score `/locabox/pose`:

```bash
/usr/bin/python3.12 scripts/make_fusion_replay_bag.py $run/odom_bag $run/gnss.lla $run/replay
ROS_PYTHON=/usr/bin/python3.12 scripts/run_fusion_on_bag.sh --bag $run/replay --ws ~/lio_ws \
  --params ros2/locabox_fusion/config/rtk_slam.yaml --out $run/node --rate 4
python3 scripts/eval_checkpoints.py $run/node/fused.tum $E/ground_truth/$s.csv --origin $origin \
  --utm-zone 32 --height-offset 48.22 --lever -0.073 -0.023 -0.172
```

`origin` in the YAML is the construction_seq2 origin. Change it per sequence,
or leave it empty to use the first fix.

On construction_seq2 this gives the same 0.106 m as the script (E-0006).

## Next: Maps

`docs/mapping.md` builds a georeferenced point cloud map from the scans and the
fused trajectory, and localizes later runs on it (E-0007).
