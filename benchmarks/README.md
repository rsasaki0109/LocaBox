# Benchmark Methodology

LocaBox development is benchmark-driven. Every localization and mapping change
should be judged against repeatable sensor data and measurable outputs.

## Benchmark Goals

Measure whether the appliance is useful in real deployment conditions:

- Does it produce a pose?
- Is the pose accurate enough?
- Does it recover after degradation?
- Is timing healthy?
- Does the map remain reusable?
- Does the system stay within compute and thermal limits?

## Dataset Requirements

Each dataset should document:

- route name
- date
- sensor configuration
- firmware and driver versions when known
- GNSS antenna placement
- IMU mounting
- LiDAR mounting
- camera mounting when used
- weather and environment notes
- reference trajectory source when available
- known anomalies

## Metrics

Localization metrics:

- absolute trajectory error
- relative pose error
- heading error
- pose availability
- convergence time
- relocalization success rate
- localization latency
- covariance consistency when measurable

Mapping metrics:

- map size
- map density
- map alignment error
- repeated-run consistency
- ghosting or double-wall observations
- map generation time
- map memory usage

Synchronization metrics:

- per-topic sensor rate
- timestamp monotonicity
- timestamp jitter
- PPS/PTP lock state
- dropped frames
- delayed frames
- LiDAR packet loss indicators

System metrics:

- CPU usage
- GPU usage
- memory usage
- storage write rate
- temperature
- throttling state
- power stability observations

## Benchmark Artifact Format

Each benchmark run should write a directory like:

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

`scripts/eval_trajectory.py` writes `metrics.json`, `report.md`, `errors.csv`,
and both `.tum` trajectories in this layout. `scripts/bag_to_tum.py` extracts
TUM trajectories from `.db3` or `.mcap` bags (Odometry, PoseStamped,
PoseWithCovarianceStamped, or NavSatFix with a local ENU origin).

`metrics.json` should be machine-readable. `report.md` should be readable by a
field engineer.

## First Benchmark Loop

Run this loop before adding architectural complexity:

1. Build or assemble Capture Hardware v0. While there is no hardware (D-0012),
   use a public dataset with ground truth.
2. Record or convert one real rosbag.
3. Generate a timing report with `scripts/audit_rosbag_timing.py`.
4. Generate a GNSS/IMU baseline trajectory.
5. Generate a LiDAR odometry trajectory.
6. Generate a pointcloud map.
7. Localize against the map.
8. Save all metrics and observations.
9. Record failures in `docs/experiments.md`.

## Scenario Matrix

| Scenario | What it tests | Main risk |
| --- | --- | --- |
| Open sky | GNSS/IMU baseline | poor calibration or frame handling |
| Urban multipath | GNSS degradation | overtrusting GNSS |
| GNSS-denied | LiDAR continuity | drift or relocalization failure |
| Repeated route | map reuse | poor map alignment |
| Stop-and-go | low-speed stability | heading instability |
| Thermal run | appliance reliability | throttling and dropped frames |
