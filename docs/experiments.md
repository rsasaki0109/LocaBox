# Experiments

This file is the engineering log for benchmark results, failed ideas,
comparisons, and field observations.

Keep entries concrete. Include commands, dataset names, hardware setup, software
revision, metrics, and failure modes.

## Experiment Template

```text
ID:
Date:
Owner:
Git revision:
Hardware:
Sensors:
Dataset / route:
Environment:
Command:
Config:
Dataset record:

Goal:

Result:

Metrics:
- ATE:
- RPE:
- pose availability:
- convergence time:
- relocalization success:
- latency:
- timestamp jitter:
- dropped frames:
- CPU / GPU / memory:
- temperature:
- map size:

Observations:

Failed ideas:

Next action:
```

## E-0001: GNSS-only vs truth on the Rig 3D sim bag (tooling validation)

```text
ID: E-0001
Date: 2026-12-16
Hardware: none (Rig 3D sensor sim, v0.2 mount study layout)
Sensors: simulated Mid-360-style LiDAR, IMU, GNSS (ZED-F9P-like fix states)
Dataset / route: one full loop of the sim world, 62.0 s, 248 m, 4 m/s,
  2000 points per LiDAR frame, 24.9 MB .mcap
Command:
  python3 scripts/bag_to_tum.py loop.mcap --topic /locabox/ground_truth/odometry --out truth.tum
  python3 scripts/bag_to_tum.py loop.mcap --topic /locabox/sensors/gnss/fix --out gnss.tum \
    --origin 35.6812 139.7671 40.0 --geo sphere
  python3 scripts/eval_trajectory.py gnss.tum truth.tum --align none \
    --ref-offset -0.14 0 0.415 --name sim-gnss-only
```

Goal:
Check that bag extraction and ATE / RPE / availability give sane numbers on a bag
with known truth. This is tooling validation (D-0008). It says nothing about
real GNSS.

Result:
The tools work end to end. 1772 truth poses and 240 GNSS fixes were read, and all
240 fixes were matched.

| Metric | RMSE | median | p95 | max |
| --- | --- | --- | --- | --- |
| ATE 3D | 1.380 m | 0.399 m | 3.273 m | 7.166 m |
| ATE horizontal | 1.005 m | 0.231 m | 2.192 m | 4.379 m |
| RPE (1.0 s) | 1.473 m | 0.390 m | 3.512 m | 6.554 m |

Pose availability: 89.7%, longest outage 5.20 s.

Horizontal error by zone (zone found from the truth position):

| Zone | fixes | RMSE | median |
| --- | --- | --- | --- |
| open lot | 89 | 0.026 m | 0.022 m |
| tree avenue | 58 | 1.172 m | 0.457 m |
| urban canyon | 58 | 1.426 m | 1.038 m |
| west road | 29 | 0.978 m | 0.734 m |
| underpass | 6 | 1.664 m | 0.891 m |

Observations:
- Error follows the sim's fix states: centimeter level in the open, meter level
  where trees or buildings block the sky. The canyon and the underpass have
  fewer fixes than their share of the drive time, which is where the
  availability loss comes from.
- The antenna lever arm matters even here. Without `--ref-offset`, ATE 3D is
  1.411 m instead of 1.380 m. On real data, compare the antenna position, not
  `rig_base`.

Failed ideas:
- An earlier test tried to resolve a 500 ns stamp offset. A float64 epoch time
  cannot hold that. Tests now use millisecond offsets.

Next action:
Run the same audit and evaluation on a public Mid-360-class dataset with ground
truth (D-0012).

## E-0002: RTK-SLAM public dataset: timing audit and checkpoint accuracy

```text
ID: E-0002
Date: 2026-12-16
Hardware: none (public dataset, D-0012)
Sensors: Livox Mid-360 + built-in IMU, Unicore UM980 RTK GNSS (SAPOS), PPS synced
Dataset / route: RTK-SLAM (docs/datasets.md), all four sequences for accuracy;
  construction_seq2 ROS 2 bag (10.5 GB, 599.5 s) for the timing audit
Dataset record: Hugging Face Willyzw/rtk-slam-dataset ros2/construction_seq2;
  checkpoints, rtk.txt and baseline trajectories from Willyzw/rtk-slam-eval f2921a5
Command: see docs/datasets.md (eval_checkpoints.py --utm-zone 32
  --height-offset 48.22, plus --lever 0 0 -0.262 for GNSS)
```

Goal:
Run the LocaBox audit and evaluation tools on real Mid-360 + RTK data with
independent ground truth. Check them against the dataset paper's published
numbers.

Result:
The checkpoint evaluation reproduces the paper's Table 4 to within 0.001 m. The
LocaBox scripts share no code with the dataset's evaluation scripts, which were
not run. Error is the 3D RMSE at the checkpoints, no alignment (offline), then
after SE3 alignment.

| Sequence | RTK fixed | checkpoints (RTK fixed at) | RTK fixed horiz. RMSE | RTK all 3D RMSE | FAST-LIO-SAM offline / SE3 | OKVIS2-X lvig offline / SE3 |
| --- | --- | --- | --- | --- | --- | --- |
| Stadtgarten 1 | 54% | 36 (16) | 0.157 m | 13.98 m | 0.068 / 0.066 m | 0.068 / 0.060 m |
| Stadtgarten 2 | 40% | 19 (6) | 0.134 m | 11.99 m | 0.100 / 0.078 m | 0.092 / 0.080 m |
| Construction 1 | 25% | 16 (3) | 0.039 m | 12.01 m | 0.248 / 0.221 m | 0.322 / 0.227 m |
| Construction 2 | 23% | 16 (3) | 0.026 m | 14.85 m | 0.374 / 0.089 m | 0.170 / 0.081 m |

Paper values: FAST-LIO-SAM offline 0.068 / 0.099 / 0.248 / 0.373 m, SE3 0.065 /
0.077 / 0.220 / 0.089 m. RTK standalone 13.98 / 11.99 / 12.01 / 14.84 m. The
small differences come from interpolating the estimate at the checkpoint time,
where the reference scripts take the nearest pose.

Timing audit of construction_seq2 (`audit_rosbag_timing.py`, header stamps
checked separately):

| Topic | rate | gap mean / std / max | notes |
| --- | --- | --- | --- |
| `/livox/points`, `/livox/lidar` | 9.807 Hz | 101.99 / 2.11 / 109.7 ms | min period 101.3 ms, never 100 |
| `/livox/imu` | 200.000 Hz | 5.00 / 0.89 / 12.9 ms | min 0.7 ms |
| `/gnss/fix` | 9.997 Hz | 100.03 / 2.58 / 300.0 ms | one 300 ms gap |
| `/camera/image_raw/compressed` | 20.000 Hz | 50.00 / 1.85 / 64.0 ms | |

No nonmonotonic stamps. Storage time equals the header stamp for every message.

GNSS from the bag: `/gnss/fix` holds 5993 messages, 1382 with `STATUS_FIX`.
These match `rtk.txt` status 4 one to one (same times, positions within 5e-10°).
At the 3 checkpoints with an RTK fix, the horizontal RMSE is 0.026 m. The other
13 checkpoints have no RTK fix within 2 s.

Observations:
- Absolute error and SE3-aligned error can differ a lot. FAST-LIO-SAM on
  Construction 2: 0.374 m offline vs 0.089 m after alignment, with a +0.29 m
  vertical bias. Report both. Never report only the aligned number for a
  localization product.
- "RTK fixed" is not always right. Under the Stadtgarten trees, 4 fixed
  checkpoints are 0.30 to 0.38 m off horizontally (TS001, TS004, TS008, TS010).
  Fixed-only filtering is not enough as a GNSS quality gate.
- Non-fixed GNSS is meters to tens of meters off: DGPS 11 to 17 m horizontal
  RMSE, float 2 to 3 m. It must not enter a fusion filter at its reported weight.
- The bag's NavSatFix status hides float, DGPS, and single fixes as NO_FIX. This
  is an interface gap for LocaBox (docs/interfaces.md).
- The Mid-360 frame period is about 102 ms, not 100 ms, in this bag. The cause
  is unknown (driver frame accumulation or a configuration). Check this on our
  own Mid-360S once hardware exists. Do not hard-code 10 Hz in deskew or audit
  thresholds.
- This bag was rebuilt with header stamps as storage time. It cannot show
  transport or recording latency. A LocaBox capture must keep both.

Failed ideas:
- Using the dataset's height corrections as given (48.5 m for GNSS) together
  with the antenna lever arm double-counted 0.28 m. A single 48.22 m offset
  plus the 0.262 m lever arm is consistent for GNSS and SLAM output.

Next action:
Run a LiDAR-inertial odometry baseline (FAST-LIO class) on construction_seq2
and evaluate it with the same command. This needs a ROS 2 environment with the
Livox driver messages.

## E-0003: FAST-LIO baseline on RTK-SLAM construction_seq2

```text
ID: E-0003
Date: 2026-12-16
Hardware: none (public dataset, D-0012); 4-core cloud container, no GPU
Dataset / route: RTK-SLAM construction_seq2 (599.5 s, 0.39 km, outdoor + indoor hall)
Software: ROS 2 Jazzy, upstream FAST-LIO ROS2 branch cc3c9e8 (two build patches,
  docs/lio-baseline.md), config configs/fast_lio/mid360_rtkslam.yaml
Command: scripts/run_lio_on_bag.sh (real-time replay, /livox/lidar CustomMsg +
  /livox/imu), then scripts/eval_checkpoints.py (docs/lio-baseline.md)
```

Goal:
Get the first LiDAR-inertial odometry number on real Mid-360 data, scored with
the same checkpoints as E-0002.

Result:
FAST-LIO ran in real time at about 40% of one core and produced 5871 poses for
5878 LiDAR frames. Two runs gave the same trajectory to within 1.4 µm. The
odometry frame is not georeferenced, so the absolute error needs an alignment.

| Evaluation | 3D RMSE | horizontal RMSE | vertical bias |
| --- | --- | --- | --- |
| SE3 aligned to the 16 checkpoints (shape only) | 0.047 m | | |
| aligned to RTK fixes of the first 30 s (21 m of travel) | 0.202 m | 0.155 m | −0.103 m |
| aligned to RTK fixes of the first 60 s (25 m of travel) | 0.136 m | 0.103 m | −0.082 m |
| aligned to all 1382 RTK fixes (offline, uses the future) | 0.085 m | 0.053 m | +0.040 m |

Indoor checkpoints with the 60 s alignment: 3D RMSE 0.156 m (11 points).
For reference on the same checkpoints (E-0002): FAST-LIO-SAM with RTK fusion
0.374 m offline and 0.089 m after SE3 alignment; OKVIS2-X lvig 0.170 m and
0.081 m. RTK alone is 14.85 m.

Observations:
- Plain FAST-LIO, initialized with one minute of RTK and then running without
  GNSS through the hall, beats the published RTK-fused FAST-LIO-SAM on this
  sequence's absolute error (0.136 m vs 0.374 m). One sequence only: do not
  generalize yet.
- Most of the remaining error is the alignment from a short GNSS segment. A
  small heading error grows with distance. That points at the LocaBox fusion
  question: keep using GNSS after start-up, but only fixes that pass a
  consistency check against the odometry (E-0002 shows false RTK fixes).
- With all fixes, the anchor residual is 0.139 m against 0.021 m for the first
  60 s. Some later fixed epochs disagree with a rigid odometry track by
  decimeters. Either odometry drift or bad fixes; not separated yet.
- `ros2 run` and `ros2 bag record` did not stop on SIGINT in this container.
  The run script starts the node binary directly and falls back to SIGTERM.

Failed ideas:
- Reporting only the SE3-aligned number (0.047 m). It hides the georeferencing
  error that a localization product actually has.

Next action:
- Run the same baseline on the other three sequences (download 13 to 17 GB each).
- Add a simple GNSS + LIO fusion with a fix consistency gate and compare it with
  the start-up-only alignment.

## Planned Benchmark Scenarios

Start with a small matrix that can be repeated often:

| Scenario | Purpose | Required sensors |
| --- | --- | --- |
| Open sky route | GNSS/IMU baseline sanity | GNSS, IMU |
| Urban multipath route | GNSS degradation behavior | GNSS, IMU, LiDAR |
| GNSS-denied segment | LiDAR localization continuity | IMU, LiDAR |
| Stop-and-go route | low-speed and stationary stability | GNSS, IMU, LiDAR |
| Repeated mapping route | map repeatability and alignment | IMU, LiDAR, optional GNSS |
| Thermal load run | sustained performance and throttling | all active sensors |

## First Experiments To Run

1. No-hardware synthetic timing dry run if no sensors are available.
2. Capture Hardware v0 recording dry run.
3. Sensor timestamp audit from a real rosbag.
4. GNSS/IMU baseline pose generation.
5. LiDAR-only odometry baseline on the same route.
6. Offline pointcloud map generation.
7. Localization against the generated map.
8. Repeat run comparison on a second bag from the same route.

## Result Rules

- Record bad results.
- Keep failed ideas.
- Prefer numeric comparisons over impressions.
- Keep benchmark commands reproducible.
- Do not change three variables in one experiment unless the goal is exploratory.
