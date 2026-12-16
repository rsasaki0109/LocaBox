# No-hardware Workflow

If no physical sensors are available, LocaBox can still make progress, but the
goal changes.

No-hardware work can validate:

- repository workflow
- benchmark artifact layout
- rosbag2 timing audit behavior
- report generation
- interface assumptions
- parser and tooling bugs

No-hardware work cannot validate:

- real sensor timestamp provenance
- GNSS/IMU behavior
- LiDAR packet loss
- camera synchronization
- thermal stability
- mapping quality
- localization robustness

## Synthetic Timing Dry Run

Run:

```bash
scripts/run_no_hardware_dry_run.sh --run-id synthetic-001 --duration 30
```

This creates:

```text
bags/synthetic-001/
benchmarks/runs/synthetic-001/
```

The synthetic bag has rosbag2-like SQLite tables and empty message payloads. It
is useful for timing tooling, not for ROS 2 replay or algorithm development.

## Rig 3D Sensor Sim Bag

The [Rig 3D page](https://rsasaki0109.github.io/LocaBox/rig.html) can export a
ROS 2 bag with message contents. Open the Sensor sim tab, press Record, drive,
then press Stop and download the `.mcap`:

- `/locabox/sensors/lidar/points`: raycast Mid-360-style scan, 10 Hz
- `/locabox/sensors/lidar/imu`: 200 Hz, derived from the motion, with noise and bias
- `/locabox/sensors/gnss/fix`: 5 Hz, only while the simulated receiver has a fix (v0.2 rig)
- `/locabox/ground_truth/odometry`: truth pose of `rig_base` in `map`
- `/tf_static`, `/diagnostics`

Audit it like a real bag:

```bash
python3 scripts/audit_rosbag_timing.py locabox-sim-v0.2-<time>.mcap --max-gap-ms 250
```

Play it back with `ros2 bag play <file>.mcap`, or open it in Foxglove. MCAP
storage is the rosbag2 default from ROS 2 Iron. On Humble, install
`ros-humble-rosbag2-storage-mcap`.

This bag can exercise drivers-to-audit plumbing, playback, RViz/Foxglove
layouts, TF trees, and deskew code paths. The same rule applies as for the
synthetic timing bag: do not tune localization or mapping on it.

The ground truth topic makes it a check for the evaluation tools:

```bash
python3 scripts/bag_to_tum.py sim.mcap --topic /locabox/ground_truth/odometry --out truth.tum
python3 scripts/bag_to_tum.py sim.mcap --topic /locabox/sensors/gnss/fix --out gnss.tum \
  --origin 35.6812 139.7671 40.0 --geo sphere
python3 scripts/eval_trajectory.py gnss.tum truth.tum --align none \
  --ref-offset -0.14 0 0.415 --out benchmarks/runs/sim-gnss
```

`--origin` is the sim map origin and `--geo sphere` matches the sim's ENU model. `--ref-offset` moves the truth from `rig_base`
to the GNSS antenna (v0.2 layout). See E-0001 in `docs/experiments.md`.

## Next Data Sources

After the synthetic dry run, the next useful data source should be one of:

- borrowed Capture Hardware v0 kit
- existing in-house rosbag
- public robotics dataset converted to rosbag2 (current path, D-0012)
- short recording from a minimal GNSS + IMU setup
- LiDAR-only rosbag from a known sensor driver

The priority is to get real timestamps and real sensor failure modes as early as
possible.

## Decision Rule

Do not tune localization or mapping behavior on synthetic timing bags. Use them
only to keep the data pipeline and benchmark tooling working.

