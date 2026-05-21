# Budget Capture Hardware v0 BOM

This BOM defines the low-cost first physical target for LocaBox.

The goal is not to buy every ideal sensor. The goal is to get real LiDAR bags
quickly, keep the system observable, and add GNSS only after LiDAR capture works.

## Purchase Priority

| Priority | Item | Decision |
| --- | --- | --- |
| Must buy | Livox Mid-360S | first real sensor target |
| Use existing | laptop or mini PC | recorder and development machine |
| Must have | Ethernet cable and power wiring | Mid-360S bringup |
| Must have | rigid mount plate | stable LiDAR geometry |
| Next buy | ZED-F9P GNSS board | GNSS/PPS and RTK experiments |
| Next buy | GNSS antenna | required with ZED-F9P |
| Defer | Jetson Orin | appliance deployment phase |
| Defer | standalone IMU | add after LiDAR/GNSS baseline |
| Defer | camera | add after bandwidth and timing are stable |
| Defer | sealed enclosure | add after field workflow is known |

## v0.1: LiDAR-only Capture

Use this first.

```text
Livox Mid-360S -> Ethernet -> laptop/mini PC -> rosbag2
```

Purpose:

- prove Mid-360S driver bringup
- record LiDAR rosbag
- audit storage timestamps
- run first LiDAR mapping experiments
- learn power, cable, mount, and thermal issues

Expected topics:

- `/locabox/sensors/lidar/points`
- `/locabox/sensors/lidar/imu`
- `/diagnostics`
- `/tf`
- `/tf_static`

## v0.2: Add GNSS

Add this after v0.1 records stable LiDAR bags.

```text
ZED-F9P -> USB/UART -> laptop/mini PC
GNSS antenna -> ZED-F9P
optional PPS observation -> diagnostics
```

Purpose:

- add GNSS fix topic
- add GNSS velocity when available
- compare GNSS trajectory with LiDAR odometry
- start timestamp and PPS experiments
- prepare GNSS/LiDAR benchmark routes

Expected additional topics:

- `/locabox/sensors/gnss/fix`
- `/locabox/sensors/gnss/vel`
- `/locabox/sync/pps`

## Compute

Selected part:

- use existing laptop or mini PC first

Reason:

- lowest cost
- easiest ROS 2 development
- easier storage and network debugging than early embedded bringup

Requirements:

- wired Ethernet for LiDAR, preferably dedicated
- enough storage for rosbag2
- Ubuntu + ROS 2 environment
- observable CPU, memory, storage, and temperature

Defer:

- Jetson Orin Nano Super or Orin NX until the data loop is working

## LiDAR

Selected part:

- Livox Mid-360S

Reason:

- affordable 360 degree 3D LiDAR
- Ethernet interface
- suitable for mobile robot mapping experiments
- small enough for a simple open-plate capture kit

Bringup notes to record:

- firmware version
- driver version
- IP address
- point topic name
- internal IMU topic name if exposed
- timestamp mode
- packet loss or driver diagnostics

## GNSS

Selected part:

- ZED-F9P board, preferably a development board with USB/UART access

Reason:

- common RTK GNSS module
- useful for GNSS/PPS experiments
- affordable compared with integrated GNSS/INS systems

Defer until:

- Mid-360S rosbag recording is stable

Required accessories:

- GNSS antenna
- antenna cable
- mounting point with sky visibility
- USB/UART connection

## IMU

Selected part:

- use Mid-360S internal IMU first if exposed by the driver

Reason:

- avoids buying a weak standalone IMU too early
- enough to start LiDAR capture and basic motion diagnostics

Defer:

- Xsens MTi-630 or similar until LiDAR/GNSS benchmark evidence shows the need

## Camera

Decision:

- defer camera from v0.1 and v0.2

Reason:

- camera adds bandwidth, calibration, exposure, and timestamp complexity
- first mapping loop should succeed with LiDAR and optional GNSS

## Power

v0.1 minimum:

- stable power supply for Mid-360S
- laptop/mini PC power
- cable strain relief

Record:

- power source
- voltage
- connector type
- any brownout or reconnect behavior

## Mechanical

v0.1 minimum:

- aluminum plate or rigid frame
- Mid-360S bracket
- cable strain relief
- known LiDAR orientation relative to the plate

Avoid:

- sealed enclosure
- hard-to-modify packaging
- mounts that flex during movement

## Estimated Purchase Set

Buy first:

- Livox Mid-360S
- power cable or adapter for Mid-360S
- Ethernet cable
- aluminum plate or rigid mounting hardware

Buy second:

- ZED-F9P board
- GNSS antenna
- USB/UART cable if needed

Do not buy yet:

- Jetson
- expensive IMU
- camera
- custom PCB
- production enclosure

