# Cost Plan v0

This document summarizes the expected cost for the first LocaBox hardware rig.

The goal is to build a practical Mid-360S capture rig without buying the full
future appliance stack too early.

## Recommended Direction

Build in this order:

```text
Phase 1:
  Mid-360S + cable + power + mount + existing PC

Phase 2:
  add low-cost x86 mini PC if needed

Phase 3:
  add ZED-F9P GNSS

Phase 4:
  add Jetson / standalone IMU / camera / enclosure only after evidence
```

## Phase 1: Use Existing PC

This is the preferred first purchase.

| Item | Estimate |
| --- | ---: |
| Livox Mid-360S | 83,600 JPY |
| 3-wire aviation connector / splitter cable | 8,000 to 15,000 JPY |
| 12 V power / fuse / switch / terminals | 3,000 to 8,000 JPY |
| Ethernet cable / clamps / small parts | 1,000 to 3,000 JPY |
| Aluminum plate / brackets / screws | 3,000 to 10,000 JPY |
| Existing laptop or mini PC | 0 JPY |
| Total | about 100,000 to 130,000 JPY |

Use this path if any laptop or mini PC with wired Ethernet and SSD/NVMe storage
is available.

## Phase 2: Add Low-cost Recorder PC

Use this if no suitable PC is available.

Minimum PC target:

- Intel N100 or better
- 16 GB RAM
- 512 GB SSD/NVMe
- wired Ethernet
- Ubuntu + ROS 2

| Item | Estimate |
| --- | ---: |
| Phase 1 hardware | 100,000 to 130,000 JPY |
| Intel N100 mini PC | 25,000 to 40,000 JPY |
| Total | about 130,000 to 160,000 JPY |

This is the practical low-cost full rig.

## Phase 2b: Better Recorder PC

Use this if mapping and SLAM experiments should run on the same box.

| Item | Estimate |
| --- | ---: |
| Phase 1 hardware | 100,000 to 130,000 JPY |
| Ryzen 5 / Core i5 mini PC | 40,000 to 70,000 JPY |
| Total | about 150,000 to 200,000 JPY |

This is more comfortable than an N100 box, but not required for first capture.

## Phase 3: Add GNSS

Add GNSS after Mid-360S capture works.

| Item | Estimate |
| --- | ---: |
| ZED-F9P board | 40,000 to 60,000 JPY |
| GNSS antenna / cable | 10,000 to 20,000 JPY |
| Additional total | about 50,000 to 80,000 JPY |

Combined totals:

| Configuration | Estimate |
| --- | ---: |
| Mid-360S rig + existing PC + GNSS | 150,000 to 210,000 JPY |
| Mid-360S rig + N100 PC + GNSS | 180,000 to 240,000 JPY |
| Mid-360S rig + better mini PC + GNSS | 200,000 to 280,000 JPY |

## What Not To Buy Yet

Defer these until benchmark evidence requires them:

- Jetson Orin
- standalone high-end IMU
- camera
- CAN-FD hardware
- sealed enclosure
- custom PCB

## Recommendation

Best first target:

```text
Mid-360S + cable + 12 V protected power + rigid mount + existing PC
```

Budget:

```text
100,000 to 130,000 JPY
```

If a PC must be purchased:

```text
Mid-360S + N100 mini PC rig
```

Budget:

```text
130,000 to 160,000 JPY
```

The first build should optimize for stable LiDAR rosbag capture, not appliance
polish.

