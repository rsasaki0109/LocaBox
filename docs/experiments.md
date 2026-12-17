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
  generalize yet. (E-0004: it does not generalize to the park sequences.)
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
  Done in E-0004.
- Add a simple GNSS + LIO fusion with a fix consistency gate and compare it with
  the start-up-only alignment.

## E-0004: FAST-LIO baseline on all four RTK-SLAM sequences

```text
ID: E-0004
Date: 2026-12-17
Hardware: none (public dataset, D-0012); 4-core cloud container
Dataset / route: RTK-SLAM, all four ROS 2 sequences (10.5 to 30.3 GB each)
Software: as E-0003 (FAST-LIO ROS2 cc3c9e8, configs/fast_lio/mid360_rtkslam.yaml)
Command: per sequence: audit_rosbag_timing.py, bag_to_tum.py --format lla,
  run_lio_on_bag.sh, eval_checkpoints.py as in docs/lio-baseline.md
```

Goal:
Check whether the E-0003 result on construction_seq2 holds on the other
sequences.

Result:
It does not hold in the park. FAST-LIO alone is good in the construction hall
and drifts by meters in the park.

3D / horizontal RMSE at the checkpoints. "start-up" aligns the odometry on the
RTK fixes of the first 30 or 60 s, then runs without GNSS. "all fixes" uses
every RTK fix of the run (offline).

| Sequence | SE3 aligned | start-up 30 s | start-up 60 s | all fixes | FAST-LIO-SAM offline / SE3 (paper) |
| --- | --- | --- | --- | --- | --- |
| Stadtgarten 1 (26.7 min) | 0.460 m | 1.366 / 0.803 m | 1.506 / 0.823 m | 0.546 / 0.520 m | 0.068 / 0.065 m |
| Stadtgarten 2 (14.6 min) | 0.222 m | 2.598 / 1.025 m | 1.032 / 1.010 m | 0.318 / 0.209 m | 0.099 / 0.077 m |
| Construction 1 (12.4 min) | 0.210 m | 0.280 / 0.150 m | 0.264 / 0.123 m | 0.241 / 0.097 m | 0.248 / 0.220 m |
| Construction 2 (10.0 min) | 0.047 m | 0.202 / 0.155 m | 0.136 / 0.103 m | 0.085 / 0.053 m | 0.373 / 0.089 m |

Timing audit (all four bags): LiDAR 9.81 to 9.86 Hz (period about 101.5 ms in
every bag), IMU 200 Hz, GNSS 10 Hz, camera 20 Hz, no nonmonotonic stamps.
Stadtgarten 1 has one IMU gap of 334 ms and one LiDAR gap of 431 ms at 1181 s,
while the rig stood still. FAST-LIO went through it. In Stadtgarten 2 the
LiDAR stream runs 58 s past the end of the IMU stream.

Observations:
- In the park, FAST-LIO drifts. Stadtgarten 2: the horizontal error grows almost
  linearly, all of it to the south, from 0.01 m to 1.77 m over 15 min (about
  0.4% of the 0.46 km path). Stadtgarten 1: the error rises from 0.07 m to
  1.2 m between 480 and 700 s and stays there. Open lawns and trees give the
  LiDAR weak constraints.
- In the hall, LiDAR geometry is strong and LIO alone matches or beats the
  RTK-fused FAST-LIO-SAM.
- Using all RTK fixes for a rigid alignment helps but cannot remove drift
  (0.55 m in Stadtgarten 1). A rigid alignment of the whole run is not fusion.
  The paper's FAST-LIO-SAM, which fuses RTK over time, stays under 0.1 m in
  the park.
- So the E-0003 conclusion was a single-sequence accident. LocaBox needs real
  GNSS + LIO fusion, with the fix consistency gate from E-0002. LIO carries the
  indoor and canopy segments. GNSS removes drift whenever a trustworthy fix
  exists.
- Stadtgarten 1 shows a vertical bias of −0.92 m with the 60 s start-up
  alignment. Leveling from a short, nearly flat anchor segment is weak in
  pitch and roll. The fusion should use gravity from the IMU, not only GNSS
  positions, to level the frame.

Next action:
GNSS + LIO fusion baseline: a pose-graph or filter that adds RTK fixes to the
FAST-LIO odometry with a consistency gate. Score it on the same four sequences.

## E-0005: GNSS + LIO fusion with a fix consistency gate

```text
ID: E-0005
Date: 2026-12-17
Hardware: none (public dataset, D-0012)
Dataset / route: RTK-SLAM, all four sequences
Software: scripts/fuse_gnss_odom.py (D-0013) on the E-0004 FAST-LIO odometry and
  the bags' /gnss/fix (STATUS_FIX only unless noted)
Command: see docs/lio-baseline.md, "GNSS + LIO fusion"
```

Goal:
Remove the park drift of E-0004 with RTK, without letting false fixes in.
Score the online (causal) output against the checkpoints.

Result:
3D RMSE at the checkpoints (horizontal in brackets). The fusion uses only
past data, like the paper's "Online" column.

| Sequence | FAST-LIO, 60 s start-up only (E-0004) | fusion | FAST-LIO-SAM online / offline (paper) |
| --- | --- | --- | --- |
| Stadtgarten 1 | 1.506 m | 0.158 m (0.097) | 0.162 / 0.068 m |
| Stadtgarten 2 | 1.032 m | 0.239 m (0.185) | 0.150 / 0.099 m |
| Construction 1 | 0.264 m | 0.277 m (0.087) | 0.256 / 0.248 m |
| Construction 2 | 0.136 m | 0.106 m (0.058) | 0.439 / 0.373 m |
| mean | 0.735 m | 0.195 m | 0.252 / 0.197 m |

All checkpoints are covered (the output starts once the fixes span 10 m, 18 to
25 s after the start). Python runtime is about 1 s per sequence.

Ablations, same data:

| Variant | Stadtgarten 1 | Stadtgarten 2 | Construction 1 | Construction 2 |
| --- | --- | --- | --- | --- |
| fusion (above) | 0.158 m | 0.239 m | 0.277 m | 0.106 m |
| no re-acquisition check | 0.255 m | 0.378 m | 0.277 m | 0.106 m |
| no gate at all | 0.520 m | 0.714 m | 0.277 m | 0.411 m |
| also feed DGPS / float / single fixes (status −1), gated | 0.167 m | 0.256 m | 0.277 m | 0.106 m |
| also feed them, no gate | 14.13 m | 11.82 m | 11.97 m | 14.91 m |

Observations:
- The gate makes non-RTK fixes harmless. Feeding every NavSatFix,
  including the meter-level DGPS ones, changes the result by under 2 cm. The
  fusion does not need to trust the receiver's fix label.
- The two failures that drove the design were in the logs, not in the averages:
  1. Near the hall entrance, 170 RTK fixes in 17 s each passed the gate with
     about 5 cm innovation, all biased the same way. Treated as independent, they
     tilted the frame by 0.47°, which is 0.35 m of height error 50 m into the
     hall. Fix: roll and pitch get almost no process noise (LIO sees gravity),
     and fixes are used at 1 Hz.
  2. After a 3 min canopy outage the covariance is wide, and the first fix back
     was a false fix (0.36 m up) that passed. Fix: after 5 s without a used
     fix, 5 consecutive fixes must agree with each other through the odometry
     before any is used.
- Without the re-acquisition check, an accepted false fix can also lock the
  gate. The good fixes that follow are rejected, and the error grows. The
  synthetic test reproduces this (tests/test_fuse_gnss_odom.py).
- Known limit: a false fix that stays at a constant bias for over 5 s right
  after a long outage will pass both checks.
- Construction 1 is the weakest relative to LIO alone. Its 3D error is
  vertical (horizontal 0.087 m) and comes from indoor odometry, not from GNSS.

Failed ideas:
- First version: 10 Hz fixes and the same process noise for all three rotation
  axes: 0.349 / 0.440 / 0.226 / 0.361 m.
- 1 Hz fixes and yaw-only rotation drift, without the re-acquisition check:
  0.255 / 0.378 / 0.277 / 0.106 m.
- These two changes and the re-acquisition check were each made after looking
  at failures on these four sequences. The parameters are physical defaults and
  were not swept, but the design was still shaped on the test data. A new
  dataset is needed for an unbiased number.

Next action:
- Score the fusion on a second dataset without changing anything (M3DGR or
  i2Nav-Robot, docs/datasets.md).
- Port the filter into a ROS 2 node that subscribes to FAST-LIO odometry and
  /gnss/fix and publishes /locabox/pose: done (E-0006).

## E-0006: GNSS + LIO fusion as a ROS 2 node

```text
ID: E-0006
Date: 2026-12-17
Hardware: none (public dataset, D-0012)
Dataset / route: RTK-SLAM construction_seq2
Software: ros2/locabox_fusion (rclpy, Jazzy) on the E-0004 FAST-LIO /Odometry bag
  and the bag's /gnss/fix (STATUS_FIX), merged with scripts/make_fusion_replay_bag.py
Command: scripts/run_fusion_on_bag.sh --rate 4 (docs/lio-baseline.md, "ROS 2 fusion node")
```

Goal:
Check that the node reproduces the offline fusion (E-0005) when fed through
ROS 2 topics in real time.

Result:

| Output | 3D RMSE | horizontal | vertical bias |
| --- | --- | --- | --- |
| `fuse_gnss_odom.py` (E-0005) | 0.106 m | 0.058 m | −0.025 m |
| node, `/locabox/pose`, 4× real time | 0.106 m | 0.058 m | −0.025 m |

The node published 5656 poses, the same count and stamps as the script. The
largest position difference between the two is 4.4 mm.

Observations:
- Before the node, the filter was rewritten as a streaming class
  (`GnssOdomFusion`: `add_fix`, `add_odom`) shared by the script and the node.
  The script's output on all four sequences was byte-identical before and after.
- The few-mm difference is arrival order. When a fix arrives after the
  odometry message that follows it, the node uses it one odometry step
  (0.1 s) later. It still interpolates the odometry at the fix time.
- Fix counts are the same as the script: 1382 received, 219 used for
  initialization, 113 used and 2 rejected by the filter. The rest were skipped
  by the 1 Hz decimation. The longest gap between fixes is 468 s, inside the hall.
- The first scripted run left a node running after a failed playback, and the
  second run then had two publishers (11312 poses). The run script now signals
  the processes themselves, not a shell wrapper.

Next action:
- Score the fusion on a second dataset without changing anything (needs a
  manual download, docs/datasets.md).

## E-0007: Point cloud map and localization on a prior map

```text
ID: E-0007
Date: 2026-12-17
Hardware: none (public dataset, D-0012)
Dataset / route: RTK-SLAM construction_seq1 and construction_seq2 (same site)
Software: FAST-LIO with /cloud_registered_body (configs/fast_lio/mid360_rtkslam_scans.yaml),
  scripts/build_map.py, scripts/localize_on_map.py (D-0014)
Command: see docs/mapping.md
```

Goal:
Build a georeferenced map from one run and localize the other run on it
without GNSS after the start. Score against the checkpoints.

Result:
3D RMSE at the checkpoints (horizontal in brackets).

| Run, map | LIO, 60 s GNSS start-up | GNSS + LIO fusion | map localization, 1 fix |
| --- | --- | --- | --- |
| Construction 2 on the Construction 1 map | 0.136 m | 0.106 m (0.058) | 0.098 m (0.047) |
| Construction 1 on the Construction 2 map | 0.269 m | 0.309 m (0.077) | 0.236 m (0.100) |
| Construction 1 without MS0004 | 0.109 m | 0.075 m (0.044) | 0.099 m (0.064) |

Construction 2 by environment: indoor 0.097 m, outdoor 0.119 m, transition
0.058 m.

- **Maps:** 2.5 M (Construction 1) and 2.1 M (Construction 2) points at
  10 cm, built in about 1 min each.
- **Start search:** found the heading in both runs (inlier ratio 0.71 and
  0.83). It moved the pose 0.13 m and 0.12 m from the first fix.
- **Matches:** 5850 of 5861 scans were used on Construction 2 and 7208 of
  7246 on Construction 1. Runtime was 92 s and 111 s, about 6× real time in
  Python on 4 cores.

Observations:
- **One fix is enough.** On Construction 2, localization with a single start
  fix is as accurate as GNSS + LIO fusion with every RTK fix. It has no
  outage to recover from, and it works the same indoors.
- **The map sets the floor.** The Construction 2 map comes from a fusion with
  0.058 m horizontal error. Localizing Construction 1 on it gives 0.064 m
  horizontal (without MS0004), worse than that run's own fusion. The
  Construction 1 map has the larger vertical error (E-0005), but Construction 2
  on it still reaches 0.098 m. Why that vertical error does not show up
  there was not checked.
- **MS0004 in Construction 1 is an outlier for every method:**

  | Method | error at MS0004 |
  | --- | --- |
  | map localization | 0.86 m |
  | fusion | 1.20 m |
  | paper FAST-LIO-SAM offline | 0.73 m |
  | paper FAST-LIO-SAM online | 0.97 m |

  The direction is the same each time (north and up). The same mark in
  Construction 2 gives 0.12 m. This most likely comes from the ground truth
  (rig not on the mark at that timestamp), so the row without MS0004 is
  given too.
- **Matches drop in the open courtyard.** Inlier ratio falls to about 0.6 at
  90 to 150 s in Construction 1. 33 matches were rejected there, and the
  odometry carried the pose.
- **FAST-LIO is not deterministic under load.** The Construction 1 run made
  for this (with a 13 GB download in parallel) has 7256 poses against 7280 in
  E-0004, and differs by up to 4 m. The fusion was rerun on it (0.309 m
  instead of 0.277 m). Construction 2, run on an idle machine, matched E-0004
  to the bit.

Next action:
- Run the localizer as a ROS 2 node next to FAST-LIO, publishing
  `/locabox/pose` like the fusion node.
- Use the map and GNSS together: map matches where the map is good, fixes
  where they pass the gate.
- Rebuild maps from several runs, or with pose-graph smoothing, to lower the
  map error.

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
