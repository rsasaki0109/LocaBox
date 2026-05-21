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

## Next Data Sources

After the synthetic dry run, the next useful data source should be one of:

- borrowed Capture Hardware v0 kit
- existing in-house rosbag
- public robotics dataset converted to rosbag2
- short recording from a minimal GNSS + IMU setup
- LiDAR-only rosbag from a known sensor driver

The priority is to get real timestamps and real sensor failure modes as early as
possible.

## Decision Rule

Do not tune localization or mapping behavior on synthetic timing bags. Use them
only to keep the data pipeline and benchmark tooling working.

