# Architecture Notes

This document records the current architecture assumptions for LocaBox. It is not
a final platform specification.

## Architecture Principle

LocaBox is an appliance, not just a ROS 2 package.

The system boundary includes:

- sensors
- time synchronization
- compute
- localization
- mapping
- ROS 2 integration
- diagnostics
- deployment
- visualization

Prefer concrete working implementations over generic extension points.

## Hardware Architecture Assumption

The first hardware target is Capture Hardware v0: a sensor recording kit for
reliable rosbag collection. It is a precursor to the final appliance.

Initial target:

```text
GNSS receiver + PPS
        |
        v
Timing / sync path -----> Jetson Orin-class computer
        |                       |
        |                       +-- ROS 2 runtime
        |                       +-- localization pipeline
        |                       +-- mapping pipeline
        |                       +-- visualization / diagnostics
        |
IMU ----------------------------+
LiDAR Ethernet -----------------+
Camera -------------------------+
CAN-FD -------------------------+
Power input / shutdown ---------+
Thermal monitoring -------------+
```

Key hardware concerns:

- PPS/PTP wiring and timestamp provenance
- LiDAR Ethernet bandwidth and packet loss
- IMU mounting rigidity and axis convention
- GNSS antenna placement and multipath
- camera trigger or timestamp path
- CAN-FD isolation and vehicle integration
- power brownout behavior
- storage write endurance
- thermal throttling under sustained mapping load

## Synchronization Assumption

Synchronization is a core product feature.

Initial sync work should answer:

- Which clock produced each timestamp?
- Is the timestamp monotonic?
- Is the sensor rate stable?
- What is the jitter distribution?
- Are PPS/PTP signals present and stable?
- Which samples were dropped or delayed?

Do not hide timing uncertainty inside localization code. Publish it as diagnostics.

## Localization Architecture Assumption

Initial localization stack:

```text
GNSS + IMU ---------------------> baseline pose
LiDAR + IMU --------------------> local odometry / scan matching
pointcloud map + LiDAR ---------> map localization
baseline + LiDAR estimate ------> quality-gated pose output
diagnostics --------------------> operator and benchmark visibility
```

Early implementation choices:

- start with one concrete GNSS/IMU baseline
- start with one concrete LiDAR odometry or scan matching path
- publish covariance or quality flags explicitly
- record localization failures instead of smoothing them away
- make rosbag replay a first-class path

Potential later additions:

- visual localization
- loop closure
- pose graph optimization
- relocalization service
- map matching against tiled maps
- persistent calibration profiles

## Mapping Architecture Assumption

Initial mapping stack:

```text
rosbag -> timing validation -> deskew -> LiDAR odometry -> submaps
                                                    |
                                                    v
                                      trajectory optimization
                                                    |
                                                    v
                                    pointcloud map + metadata
```

Map artifacts should include metadata:

- coordinate frame
- source dataset
- sensor configuration
- timestamp range
- map resolution
- filter parameters
- generation command
- known limitations

Potential later additions:

- map compression
- map tiling
- map alignment
- multi-session map update
- map streaming
- semantic map layers
- VLM-assisted annotations

## Deployment Architecture Assumption

Initial deployment should be boring and observable:

- systemd or container-based startup
- fixed config path
- explicit logs
- health checks
- local data directory
- controlled shutdown
- benchmark and replay mode separate from live mode

Avoid building an orchestration platform before the localization and mapping loop
is measured.

## Visualization Architecture Assumption

Initial visualization:

- RViz for ROS 2 live state
- plots for benchmark outputs
- text diagnostics for sync and resource health

Dedicated dashboards come after the first field workflow is clear.
