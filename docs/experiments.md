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
