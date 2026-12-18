# LocaBox

[![LocaBox Rig 3D: the Capture Rig model with exploded view, then a simulated drive with LiDAR, IMU and GNSS through an urban canyon and an underpass](site/assets/rig-3d.webp)](https://rsasaki0109.github.io/LocaBox/)

**[▶ Rig 3D + sensor sim](https://rsasaki0109.github.io/LocaBox/)** ·
**[▶ Timing Lab](https://rsasaki0109.github.io/LocaBox/lab.html)** ·
**[▶ Map localization](https://rsasaki0109.github.io/LocaBox/map.html)**

LocaBox is a localization + mapping appliance platform for real-world robotics.

It aims to be a box that connects GNSS, LiDAR, cameras, and IMU, then produces
robust pose, maps, timing diagnostics, and ROS 2 interfaces for deployment.

LocaBox is not a single ROS 2 package, a benchmark-only research repository, or
a simulator-only prototype. The target is a hardware + software system for
operational robotics:

- Localization ECU
- Robotics edge computer
- Mapping appliance
- Multi-sensor fusion system
- Spatial AI compute platform

## Try It In The Browser

[LocaBox Rig 3D](https://rsasaki0109.github.io/LocaBox/) is a 3D model
of Capture Rig v0.1 / v0.2 (Mid-360S, recorder, power branch, ZED-F9P and GNSS
antenna) built from [hardware/build-spec-v0.md](hardware/build-spec-v0.md).

- **Hardware**: orbit, exploded view, part specs, LiDAR FOV, TF frames, and a
  FOV check that reports self-occlusion and ground blind radius as you change
  LiDAR pitch, spacer height, antenna mast height and mount height. It also
  prints matching `static_transform_publisher` commands.
- **Sensor sim**: drive the rig on a cart around a small town. The LiDAR is
  raycast with a non-repetitive pattern, the IMU is derived from the motion, and
  GNSS satellites are ray-tested against buildings, trees and an underpass, so
  the fix drops from RTK FIX to FLOAT, single or no fix. Press Record to get a
  ROS 2 bag (`.mcap` with PointCloud2, Imu, NavSatFix and ground-truth
  odometry) and to audit its timestamps in the Timing Lab.

[LocaBox Timing Lab](https://rsasaki0109.github.io/LocaBox/lab.html) runs the
no-hardware timing dry run in the browser: generate synthetic sensor streams,
inject faults (LiDAR outage, IMU buffering, GNSS rate drift), replay them, and
see the `audit_rosbag_timing.py` table update live. The Fault Hunt tab is a
small game: find the misbehaving topic in a field bag.

[LocaBox Map Localization](https://rsasaki0109.github.io/LocaBox/map.html) shows
real data: a Livox Mid-360 run from the RTK-SLAM dataset, localized on a point
cloud map built from an earlier run at the same construction site, with one
GNSS fix at the start. Orbit the map, play the run back, see where map matches
were rejected, and compare each surveyed checkpoint's error with GNSS + LIO
fusion and LIO alone (E-0007, [docs/mapping.md](docs/mapping.md)).

![Timing Lab demo](site/assets/timing-lab.gif)

Both pages are static files in [site/](site/). The simulation is approximate:
use it to reason about mounting and coverage, not to tune localization.

## Current Status

This repository is in the early design and bringup phase.

The immediate goal is not a full localization product. The immediate goal is to
make the first real data loop work:

```text
capture sensors -> record rosbag -> audit timing -> benchmark -> improve
```

There is no hardware for now (D-0012). Until there is, the real-data loop runs on
public datasets with a Mid-360-class LiDAR and ground truth, converted to LocaBox
topics. The repository also includes a no-hardware dry run and a browser sensor
sim for validating timing and benchmark artifacts. Synthetic data is only for
tooling validation; real localization and mapping work requires real sensor
data.

## Development Principle

LocaBox follows an implementation-first workflow:

```text
experiment -> benchmark -> simplify -> converge
```

Avoid early giant abstractions, plugin systems, and architecture that exists only
for imagined future use. Add structure when measured implementation pressure
proves it is needed.

## MVP Direction

MVP v0.1 should prove that LocaBox can process recorded real-world sensor data
and produce useful outputs:

- rosbag replay workflow for GNSS, IMU, LiDAR, and optional camera data
- timestamp and synchronization diagnostics
- GNSS/IMU baseline pose estimation
- LiDAR odometry or scan matching baseline
- offline LiDAR map generation
- localization against a generated pointcloud map
- ROS 2 pose, odometry, map, TF, and diagnostics interfaces
- benchmark artifacts for accuracy, availability, latency, timing, and resources
- RViz-based visualization plus static benchmark reports

Hardware is deferred for now (D-0012), so the first real data comes from public
datasets. When hardware is bought, the budget path is Mid-360S first: record
LiDAR bags with an existing laptop or mini PC, then add ZED-F9P GNSS after LiDAR
capture is stable.

## Repository Layout

```text
LocaBox/
  README.md
  benchmarks/
    README.md
  configs/
    capture_topics_mid360s_v0.txt
    capture_topics_v0.txt
    fast_lio/mid360_rtkslam.yaml
    fast_lio/mid360_rtkslam_scans.yaml   same, with /cloud_registered_body for mapping
  docs/
    architecture.md
    datasets.md
    decisions.md
    experiments.md
    interfaces.md
    lio-baseline.md
    mapping.md
    no-hardware-workflow.md
    roadmap.md
  hardware/
    bom-v0.md
    build-spec-v0.md
    capture-kit-v0.md
    cost-plan-v0.md
    dataset-record-template.md
    mid360s-bringup.md
    mount-study-v0.md
    power-network-v0.md
    purchase-checklist-v0.md
    purchase-shortlist-v0.md
  ros2/
    livox_ros_driver/      Livox CustomMsg definitions only, for bag replay
    locabox_fusion/        rclpy node: GNSS + odometry fusion -> /locabox/pose
  scripts/
    audit_rosbag_timing.py
    bag_io.py              shared .db3 / .mcap reader and CDR decoders
    bag_to_tum.py          pose or GNSS fix topic -> TUM trajectory (or raw lat/lon)
    build_map.py           scans + fused poses -> georeferenced PCD map
    check_capture_topics.sh
    create_synthetic_rosbag2.py
    eval_checkpoints.py    absolute error against surveyed UTM checkpoints
    eval_trajectory.py     ATE / RPE / availability against a reference
    export_map_view.py     map localization run -> data for site/map.html
    fuse_gnss_odom.py      causal GNSS + odometry fusion with fix gating
    geodesy.py             WGS84 ENU and UTM conversions
    localize_on_map.py     scan-to-map ICP localization on a prior map
    make_fusion_replay_bag.py  odometry bag + GNSS fixes -> replay bag for the node
    pcd_map.py             PCD I/O, voxel filter, scans from bags (numpy)
    record_capture_v0.sh
    run_fusion_on_bag.sh   replay a bag through the fusion node and record /locabox/pose
    run_lio_on_bag.sh      replay a bag into FAST-LIO and record its odometry
    run_no_hardware_dry_run.sh
  site/
    index.html      Rig 3D + sensor sim (site root)
    lab.html        Timing Lab
    map.html        map localization viewer
    js/rig/         model, world raycaster, simulation, MCAP writer
    vendor/three/   three.js r171 (MIT)
  tests/
    test_audit_rosbag_timing.py
    test_eval_checkpoints.py
    test_eval_trajectory.py
    test_fuse_gnss_odom.py
```

Implementation directories such as `localization/`, `mapping/`,
`deployment/`, and `visualization/` should be added when actual working artifacts
belong there.

## Quick Start

### No Hardware Available

Run a synthetic timing dry run:

```bash
scripts/run_no_hardware_dry_run.sh --run-id synthetic-001 --duration 30
```

This creates:

```text
bags/synthetic-001/
benchmarks/runs/synthetic-001/
```

This validates the timing-audit and benchmark artifact flow only. It does not
validate sensor behavior, localization, mapping, or synchronization quality.

For a bag with real message contents (point clouds, IMU, GNSS, ground truth),
record one in the [Rig 3D sensor sim](https://rsasaki0109.github.io/LocaBox/)
and audit the downloaded `.mcap` the same way. `audit_rosbag_timing.py` reads
both `.db3` and uncompressed `.mcap` bags. See
[docs/no-hardware-workflow.md](docs/no-hardware-workflow.md).

Evaluate a trajectory against a reference (ATE, RPE, pose availability):

```bash
python3 scripts/bag_to_tum.py sim.mcap --topic /locabox/ground_truth/odometry --out truth.tum
python3 scripts/bag_to_tum.py sim.mcap --topic /locabox/sensors/gnss/fix --out gnss.tum \
  --origin 35.6812 139.7671 40.0 --geo sphere
python3 scripts/eval_trajectory.py gnss.tum truth.tum --align none \
  --ref-offset -0.14 0 0.415 --out benchmarks/runs/sim-gnss
```

`--align` is `none`, `yaw` (4-DoF, for gravity-aligned odometry), or `se3`.
The output directory gets `metrics.json`, `report.md`, `errors.csv`, and both
trajectories in TUM format.

For datasets whose ground truth is surveyed checkpoints instead of a trajectory,
`scripts/eval_checkpoints.py` reports the absolute error at each checkpoint in
UTM. See [docs/datasets.md](docs/datasets.md) for the RTK-SLAM dataset (real
Mid-360 + RTK GNSS), and E-0002 in [docs/experiments.md](docs/experiments.md)
for the first results. The FAST-LIO baseline is in
[docs/lio-baseline.md](docs/lio-baseline.md) (E-0003). Map building and
localization on a prior map are in [docs/mapping.md](docs/mapping.md) (E-0007).

Tests:

```bash
python3 -m unittest discover -s tests
```

### Capture Hardware Available

Check expected ROS 2 topics:

```bash
scripts/check_capture_topics.sh
```

Record a short bag:

```bash
scripts/record_capture_v0.sh --run-id dry-run-001 --duration 60
```

Audit timing:

```bash
python3 scripts/audit_rosbag_timing.py bags/dry-run-001 \
  --max-gap-ms 200 \
  --json benchmarks/runs/dry-run-001/metrics.json \
  --csv benchmarks/runs/dry-run-001/timing.csv
```

Edit [configs/capture_topics_v0.txt](configs/capture_topics_v0.txt) to match
the actual sensor drivers and topic names.

For the Mid-360S-first path, see
[hardware/mid360s-bringup.md](hardware/mid360s-bringup.md).

## Hardware Assumptions

Initial target hardware:

- Livox Mid-360S
- existing laptop or mini PC
- stable LiDAR power and Ethernet
- rigid mounting plate
- ZED-F9P GNSS board as the next addition
- Jetson, standalone IMU, camera, CAN-FD, and enclosure deferred

LocaBox does not attempt to build a custom SoC. The differentiator is sensor
synchronization, deployment reliability, thermal stability, and robotics
operability.

## Core Interfaces

Initial ROS 2 interface details are documented in
[docs/interfaces.md](docs/interfaces.md).

Primary outputs:

- `/locabox/pose`
- `/locabox/odometry`
- `/locabox/map/points`
- `/locabox/map/submaps`
- `/locabox/diagnostics`
- `/tf`
- `/tf_static`

## Documentation

Important working documents:

- [docs/architecture.md](docs/architecture.md): current system assumptions
- [docs/datasets.md](docs/datasets.md): public datasets in use, topic and frame mapping
- [docs/decisions.md](docs/decisions.md): decisions, rejected alternatives, tradeoffs
- [docs/lio-baseline.md](docs/lio-baseline.md): FAST-LIO baseline setup, run, and evaluation
- [docs/mapping.md](docs/mapping.md): point cloud map building and localization on a prior map
- [docs/experiments.md](docs/experiments.md): benchmark log and failed ideas
- [docs/interfaces.md](docs/interfaces.md): ROS 2 and artifact interfaces
- [docs/no-hardware-workflow.md](docs/no-hardware-workflow.md): synthetic dry run path
- [docs/roadmap.md](docs/roadmap.md): implementation milestones
- [hardware/build-spec-v0.md](hardware/build-spec-v0.md): physical build target
- [hardware/capture-kit-v0.md](hardware/capture-kit-v0.md): first recording kit plan
- [hardware/cost-plan-v0.md](hardware/cost-plan-v0.md): budget estimate
- [hardware/mid360s-bringup.md](hardware/mid360s-bringup.md): Mid-360S bringup plan
- [hardware/mount-study-v0.md](hardware/mount-study-v0.md): LiDAR spacer, antenna mast, and FOV self-occlusion study
- [hardware/power-network-v0.md](hardware/power-network-v0.md): power and Ethernet plan
- [hardware/purchase-checklist-v0.md](hardware/purchase-checklist-v0.md): purchase checklist
- [hardware/purchase-shortlist-v0.md](hardware/purchase-shortlist-v0.md): purchase candidates
- [benchmarks/README.md](benchmarks/README.md): benchmark methodology

## Roadmap

Near-term milestones:

1. Validate the no-hardware dry run. Done.
2. Trajectory evaluation tooling (ATE / RPE / availability). Done.
3. Audit and evaluate a public Mid-360-class dataset with ground truth. Done
   for RTK-SLAM (E-0002).
4. Run a LiDAR-inertial odometry baseline on it. Done: FAST-LIO on all four
   RTK-SLAM sequences (E-0004).
5. GNSS + LIO fusion with fix gating. Done: 0.195 m mean 3D error online on
   RTK-SLAM (E-0005). Also runs as a ROS 2 node publishing `/locabox/pose`
   (E-0006). Next: a second dataset.
6. Build a georeferenced pointcloud map and localize against it. Done: 0.098 m
   3D error on Construction 2 against the Construction 1 map with one GNSS fix
   at the start (E-0007). Next: a ROS 2 node, maps from several runs.
7. Package a repeatable edge deployment path.
8. When hardware can be bought: bring up Mid-360S, record a LocaBox bag, add ZED-F9P GNSS.

The long-term goal is a robust localization + mapping appliance for real-world
robotics deployment.
