# Capture Hardware v0

Capture Hardware v0 is the first physical LocaBox target.

Its job is not to be the final appliance. Its job is to collect reliable real
sensor data so localization, mapping, timing, and benchmark work can converge on
field evidence.

## Goal

Build a portable sensor recording kit that can produce repeatable rosbag data
from GNSS, IMU, LiDAR, and optional cameras.

Primary outputs:

- rosbag2 recordings
- sensor calibration notes
- timing diagnostics
- hardware configuration records
- field observations

Use `hardware/bom-v0.md` to record the actual parts in the first kit.
Use `hardware/build-spec-v0.md` as the build target.

## Non-goals

- custom SoC
- custom carrier board
- production enclosure certification
- polished operator UI
- autonomous live localization appliance behavior

## Budget v0 Decision

The first physical build is Mid-360S first.

```text
v0.1:
  Livox Mid-360S -> Ethernet -> laptop/mini PC -> rosbag2

v0.2:
  ZED-F9P -> USB/UART -> laptop/mini PC
  GNSS antenna -> ZED-F9P
```

Defer Jetson, standalone IMU, camera, CAN-FD, and sealed enclosure until the
LiDAR capture and timing audit loop works.

## Minimal Hardware

Baseline parts:

| Part | Requirement |
| --- | --- |
| Compute | existing laptop or mini PC first |
| Storage | SSD/NVMe sized for LiDAR rosbag recording |
| GNSS | ZED-F9P class receiver, added in v0.2 |
| IMU | Mid-360S internal IMU first, standalone IMU deferred |
| LiDAR | Livox Mid-360S |
| Camera | deferred |
| Network | dedicated Ethernet path for LiDAR |
| Power | stable power for LiDAR and recorder |
| Time | LiDAR timestamp mode first, GNSS/PPS in v0.2 |
| Mounting | rigid sensor mounting with measurable extrinsics |
| Thermal | sustained recording without throttling |

## Recommended v0 Topology

```text
v0.1:

Livox Mid-360S --- Ethernet --- laptop/mini PC --- rosbag2
        |
        +--- power

v0.2:

GNSS antenna --- ZED-F9P --- USB/UART --- laptop/mini PC
                     |
                     +--- optional PPS diagnostics
```

## Capture Requirements

The v0 kit must make these facts visible:

- exact sensor model and firmware when known
- sensor mounting location
- sensor frame convention
- extrinsic calibration assumption
- timestamp source for each topic
- GNSS PPS availability
- LiDAR packet loss indicators when available
- recording start and stop time
- dropped topic or delayed topic evidence
- compute temperature and storage pressure

## Field Checklist

Before recording:

- verify Mid-360S power
- verify LiDAR Ethernet link speed
- verify storage free space
- verify system time and timezone
- verify GNSS antenna and PPS/PTP status when using v0.2
- record sensor configuration
- record vehicle or robot mounting notes

During recording:

- monitor topic rates
- monitor storage write rate
- monitor CPU, GPU, memory, and temperature
- record route notes and environment conditions

After recording:

- run `scripts/audit_rosbag_timing.py`
- save timing CSV and JSON
- write an experiment entry in `docs/experiments.md`
- copy hardware notes into the dataset record

## Recording Procedure

Use the default topic list as a starting point:

```bash
configs/capture_topics_v0.txt
```

Record a short dry run:

```bash
scripts/check_capture_topics.sh
scripts/record_capture_v0.sh --run-id dry-run-001 --duration 60
```

Then audit the recorded bag:

```bash
python3 scripts/audit_rosbag_timing.py bags/dry-run-001 \
  --max-gap-ms 200 \
  --json benchmarks/runs/dry-run-001/metrics.json \
  --csv benchmarks/runs/dry-run-001/timing.csv
```

For every field capture, fill in
`hardware/dataset-record-template.md` and keep it with the dataset notes.

## Build Documents

- `hardware/build-spec-v0.md`: physical build target
- `hardware/cost-plan-v0.md`: expected budget ranges
- `hardware/power-network-v0.md`: power and Ethernet plan
- `hardware/purchase-checklist-v0.md`: first purchase checklist
- `hardware/purchase-shortlist-v0.md`: concrete purchase candidates
- `hardware/mid360s-bringup.md`: first sensor bringup procedure

## First Build Decision

Use off-the-shelf hardware first. Do not design a PCB until repeated field
captures show exactly which timing, power, I/O, or mechanical problem requires
custom hardware.

The first purchase target is Livox Mid-360S. Use an existing laptop or mini PC as
the recorder. Add ZED-F9P after LiDAR capture is stable.

## Open Questions

- Which exact Mid-360S driver and ROS 2 branch should be used?
- What topic names does the driver expose by default?
- What timestamp mode should be used in v0.1?
- Which ZED-F9P development board is easiest to source?
- How should PPS be observed in v0.2 without custom hardware?
