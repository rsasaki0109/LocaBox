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
    --origin 35.6812 139.7671 40.0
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
