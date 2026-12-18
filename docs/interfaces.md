# Interfaces

This document defines the current minimal ROS 2 and artifact interfaces. These
interfaces are allowed to change during MVP development, but changes should be
recorded here.

## Frame Assumptions

Initial frames:

| Frame | Meaning |
| --- | --- |
| `map` | persistent map frame |
| `odom` | locally continuous odometry frame |
| `base_link` | robot or LocaBox body frame |
| `gnss_link` | GNSS antenna reference |
| `imu_link` | IMU frame |
| `lidar_link` | LiDAR frame |
| `camera_*` | camera optical frames |

Expected TF relationship:

```text
map -> odom -> base_link -> sensor frames
```

The fusion node (`ros2/locabox_fusion`) publishes `map -> <odometry frame>`,
taking the frame from the odometry header. With FAST-LIO that frame is
`camera_init` and the body frame is `body` (IMU), so the tree is
`map -> camera_init -> body`.

## Input Topics

Prefer standard ROS 2 message types until a custom message is clearly necessary.

| Topic | Type | Notes |
| --- | --- | --- |
| `/locabox/sensors/gnss/fix` | `sensor_msgs/NavSatFix` | GNSS fix |
| `/locabox/sensors/gnss/vel` | `geometry_msgs/TwistStamped` | optional GNSS velocity |
| `/locabox/sensors/imu` | `sensor_msgs/Imu` | IMU data |
| `/locabox/sensors/lidar/points` | `sensor_msgs/PointCloud2` | raw or driver-normalized LiDAR points |
| `/locabox/sensors/camera/<name>/image` | `sensor_msgs/Image` | optional camera image |
| `/locabox/sensors/camera/<name>/camera_info` | `sensor_msgs/CameraInfo` | optional camera calibration |
| `/locabox/sync/pps` | TBD | PPS diagnostics or event stream |

`NavSatFix.status` cannot tell RTK fixed from RTK float, DGPS, or single point.
Public bags encode it differently. The RTK-SLAM dataset, for example, marks
every non-RTK-fixed position as `STATUS_NO_FIX` (E-0002). LocaBox needs the
receiver's own fix type next to the fix. That is open: a diagnostics key or a
small custom message.

## Simulation-only Topics

Bags exported from the Rig 3D sensor sim (`site/index.html`) also carry ground
truth. Real capture bags never have it.

| Topic | Type | Notes |
| --- | --- | --- |
| `/locabox/ground_truth/odometry` | `nav_msgs/Odometry` | `map` -> `rig_base` truth pose and body-frame twist, about 28.6 Hz |

The sim's `/locabox/sensors/lidar/points` uses the `livox_ros_driver2` point
layout: `x y z intensity` (float32), `tag line` (uint8), and `timestamp`
(float64, ns), with a point step of 26. Points are raw (not deskewed) in
`lidar_link`. The sim's `/locabox/sensors/lidar/imu` reports linear
acceleration in m/s². The real Livox driver may report it in g: check before
mixing bags.

## Output Topics

| Topic | Type | Notes |
| --- | --- | --- |
| `/locabox/pose` | `geometry_msgs/PoseWithCovarianceStamped` | primary pose output in `map` |
| `/locabox/odometry` | `nav_msgs/Odometry` | locally continuous odometry |
| `/locabox/path` | `nav_msgs/Path` | visualization and debug |
| `/locabox/map/points` | `sensor_msgs/PointCloud2` | active pointcloud map |
| `/locabox/map/submaps` | TBD | submap metadata or visualization |
| `/locabox/diagnostics` | `diagnostic_msgs/DiagnosticArray` | health, timing, quality |
| `/tf` | `tf2_msgs/TFMessage` | dynamic transforms |
| `/tf_static` | `tf2_msgs/TFMessage` | sensor extrinsics |

## Diagnostics

Diagnostics should expose:

- sensor connection state
- sensor data rate
- timestamp source
- timestamp jitter
- dropped frames
- GNSS fix quality
- IMU saturation or missing data
- LiDAR packet loss or scan gaps
- pose covariance or quality class
- localization mode
- map loaded state
- CPU, GPU, memory, storage, and temperature

## Services

| Service | Purpose |
| --- | --- |
| `/locabox/load_map` | load a map artifact |
| `/locabox/save_map` | save current map artifact |
| `/locabox/start_mapping` | start mapping mode |
| `/locabox/stop_mapping` | stop mapping mode |
| `/locabox/reset_localization` | reset localization state |
| `/locabox/set_initial_pose` | provide an initial pose estimate |

Exact service types are TBD. Prefer standard types where practical.

## Map Artifact Assumption

Map outputs should include:

```text
map/
  map.pcd
  metadata.yaml
  trajectory.tum
  diagnostics.json
```

`metadata.yaml` should include:

- map frame
- creation timestamp
- source dataset
- sensor configuration
- extrinsic calibration reference
- resolution or voxel size
- filters
- coordinate convention
- known limitations

## Benchmark Artifact Assumption

Each benchmark run should produce:

```text
benchmark_run/
  config.yaml
  metrics.json
  trajectory_estimated.tum
  trajectory_reference.tum
  timing.csv
  resources.csv
  report.md
```

