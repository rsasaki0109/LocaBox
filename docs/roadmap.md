# Roadmap

LocaBox should converge through implementation and measurement, not through
large upfront architecture.

## Current Path (D-0012)

No hardware for now. Milestone 1 is deferred. The working order is:

1. Trajectory evaluation tooling (`scripts/bag_to_tum.py`,
   `scripts/eval_trajectory.py`): done, validated on the Rig 3D sim bag.
2. A public Mid-360-class dataset with ground truth, run through the timing
   audit and evaluation (Milestone 2 on real data): done with RTK-SLAM
   (`docs/datasets.md`, E-0002).
3. A LiDAR-inertial odometry baseline (for example FAST-LIO) evaluated against
   that ground truth (Milestone 4 on real data): FAST-LIO on all four
   RTK-SLAM sequences done (`docs/lio-baseline.md`, E-0003, E-0004).
4. GNSS + LIO fusion with a fix consistency gate, scored on the same
   sequences: done (`scripts/fuse_gnss_odom.py`, D-0013, E-0005).
5. Port the fusion to a ROS 2 node publishing `/locabox/pose`: done
   (`ros2/locabox_fusion`, E-0006).
6. Build a georeferenced pointcloud map from the fused trajectory and localize
   later runs against it: done (`scripts/build_map.py`,
   `scripts/localize_on_map.py`, D-0014, E-0007).
7. Score the fusion unchanged on a second dataset. This needs a manual
   download (M3DGR or i2Nav-Robot are on OneDrive / Alipan, which the build
   container cannot reach).

Milestone 1 resumes when hardware can be bought.

## Milestone 0: Repository Baseline

Goal:
Create the minimal working repository memory.

Exit criteria:

- README defines product direction and MVP scope.
- `docs/decisions.md` contains initial tradeoffs.
- `docs/interfaces.md` defines first ROS 2 interface assumptions.
- `docs/experiments.md` contains benchmark log format.
- benchmark methodology is documented.

## Milestone 1: Capture Hardware v0

Status: deferred (D-0012).

Goal:
Build the first physical recording kit for real rosbag collection.

Deliverables:

- compute, GNSS, IMU, LiDAR, storage, power, and mounting notes
- `hardware/bom-v0.md`
- `hardware/build-spec-v0.md`
- `hardware/cost-plan-v0.md`
- `hardware/mid360s-bringup.md`
- `hardware/power-network-v0.md`
- `hardware/purchase-checklist-v0.md`
- `hardware/purchase-shortlist-v0.md`
- PPS/PTP wiring assumption
- sensor frame and extrinsic assumptions
- field recording checklist
- `configs/capture_topics_mid360s_v0.txt`
- `configs/capture_topics_v0.txt`
- `scripts/check_capture_topics.sh`
- `scripts/record_capture_v0.sh`
- `hardware/dataset-record-template.md`
- first rosbag collection procedure
- link to [hardware/capture-kit-v0.md](../hardware/capture-kit-v0.md)

Exit criteria:

- one real sensor setup can record a rosbag2 dataset
- Mid-360S pointcloud topic is recorded first
- hardware configuration is documented with the dataset
- thermal, storage, and topic-rate health are observed during capture

Fallback when hardware is not available:

- run `scripts/run_no_hardware_dry_run.sh`
- verify benchmark artifact generation
- move to existing, borrowed, or public real sensor data as soon as possible

## Milestone 2: Rosbag Timing Audit

Goal:
Load real sensor data and report timing quality.

Deliverables:

- `scripts/audit_rosbag_timing.py`
- rosbag input path
- per-topic rate report
- timestamp monotonicity check
- jitter summary
- dropped-frame estimate
- PPS/PTP presence report when available

Exit criteria:

- one real dataset produces a timing report
- failures are visible in `docs/experiments.md`

## Milestone 3: GNSS/IMU Baseline Localization

Goal:
Produce a baseline pose from GNSS and IMU.

Deliverables:

- ROS 2 pose output
- covariance or quality estimate
- benchmark against reference trajectory when available
- visualization in RViz

Exit criteria:

- baseline pose can be replayed and plotted
- benchmark artifacts are saved

## Milestone 4: LiDAR Mapping Baseline

Goal:
Generate a pointcloud map from a real route.

Deliverables:

- LiDAR preprocessing
- optional IMU-based deskew
- trajectory estimate
- pointcloud map export
- map metadata

Exit criteria:

- generated map can be loaded and viewed
- map generation command is reproducible

## Milestone 5: Map-Based Localization

Goal:
Localize against a generated pointcloud map.

Deliverables:

- map loading path
- scan-to-map matching or equivalent baseline
- pose output in `map`
- relocalization behavior
- failure diagnostics

Exit criteria:

- replay on a second route produces pose against the map
- pose availability and relocalization success are measured

## Milestone 6: Synchronization Diagnostics

Goal:
Make timing behavior operationally visible.

Deliverables:

- PPS/PTP diagnostics
- sensor timestamp provenance
- jitter plots
- sync health status

Exit criteria:

- operator can tell whether localization failures are timing-related

## Milestone 7: Appliance Deployment

Goal:
Run the stack as an edge appliance.

Deliverables:

- Jetson setup notes
- service or container startup
- config path
- log path
- data path
- controlled shutdown behavior
- thermal and resource monitoring

Exit criteria:

- system can boot into a known LocaBox runtime mode
- replay and live modes are distinct

## Milestone 8: Field Trial Loop

Goal:
Run repeated real-world trials and use results to simplify the system.

Deliverables:

- fixed field route
- repeatable benchmark command
- failure log
- map update observations
- operator notes

Exit criteria:

- at least three repeated runs are compared numerically
- next simplification or implementation change is chosen from benchmark evidence
