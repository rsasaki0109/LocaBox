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

## Non-goals

- custom SoC
- custom carrier board
- production enclosure certification
- polished operator UI
- autonomous live localization appliance behavior

## Minimal Hardware

Baseline parts:

| Part | Requirement |
| --- | --- |
| Compute | Jetson Orin-class computer or equivalent x86 edge computer |
| Storage | NVMe SSD sized for raw LiDAR and camera recording |
| GNSS | receiver with PPS output and raw fix data |
| IMU | rigidly mounted IMU with documented frame convention |
| LiDAR | Ethernet LiDAR with timestamp documentation |
| Camera | optional, preferably hardware-trigger capable |
| Network | dedicated Ethernet path for LiDAR |
| Power | stable DC input with safe shutdown path |
| Time | PPS and/or PTP path recorded as diagnostics |
| Mounting | rigid sensor mounting with measurable extrinsics |
| Thermal | sustained recording without throttling |

## Recommended v0 Topology

```text
GNSS antenna
    |
GNSS receiver ---- PPS ----+
    |                      |
    +---- serial/USB ------+
                           |
IMU -----------------------+---- compute ---- NVMe rosbag storage
                           |
LiDAR --- Ethernet --------+
                           |
Camera -- USB/GMSL/Eth ----+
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

- verify GNSS antenna connection
- verify IMU rigid mounting
- verify LiDAR Ethernet link speed
- verify storage free space
- verify system time and timezone
- verify PPS/PTP status when available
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

## First Build Decision

Use off-the-shelf hardware first. Do not design a PCB until repeated field
captures show exactly which timing, power, I/O, or mechanical problem requires
custom hardware.

## Open Questions

- Which GNSS receiver is the first target?
- Which IMU is the first target?
- Which LiDAR model is the first target?
- Is Jetson Orin the recorder, or should early capture use x86 for easier I/O?
- Is PPS wired only to GNSS/IMU, or also into the compute platform?
- Is camera capture part of v0 or deferred to v0.2?
