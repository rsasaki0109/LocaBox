# Budget Hardware Build Spec v0

This is the concrete first hardware build for LocaBox.

The target is a low-cost LiDAR capture rig, not a sealed production appliance.
It should be easy to inspect, rewire, remount, and debug.

## Build Target

```text
LocaBox Capture Rig v0.1

Livox Mid-360S
  |-- Ethernet --> laptop or mini PC
  |-- DC power
  |-- rigid mount plate

laptop or mini PC
  |-- ros2 driver
  |-- rosbag2 storage
  |-- timing audit
```

## Success Criteria

The build is complete when it can:

- power Mid-360S safely
- connect Mid-360S over Ethernet
- run the Livox ROS 2 driver
- expose pointcloud and IMU topics
- record a 60 second rosbag
- run `scripts/audit_rosbag_timing.py`
- repeat the recording without reconnect or thermal issues
- preserve hardware notes with the dataset

## Design Constraints

Use official Mid-360S limits as hard constraints:

| Item | Constraint |
| --- | --- |
| LiDAR power input | 9 to 27 V DC |
| Typical LiDAR power | 6.5 W |
| Cold self-heating peak | design for at least 14 W |
| Data port | 100 BASE-TX Ethernet |
| Synchronization support | IEEE 1588-2008 PTPv2 and GPS |
| LiDAR dimensions | 65 x 65 x 60 mm |
| LiDAR weight | 265 g |
| Operating temperature | -20 C to 55 C |
| IP rating | IP67 |

Do not design to the typical 6.5 W only. Size the power path for the 14 W
self-heating condition plus margin.

Reference sources:

- Livox Mid-360S specs: https://www.livoxtech.com/mid-360s/specs
- Livox ROS driver 2: https://github.com/Livox-SDK/livox_ros_driver2
- Mid-360S support page: https://www.livoxtech.com/support/mid-360s

## Mechanical Layout

Use an open plate first.

Recommended:

- 3 mm to 5 mm aluminum plate
- Mid-360S mounted near the center front (base center about 90 mm ahead of
  plate center), level, on a 40 mm rigid spacer
- cable exit with strain relief
- laptop or mini PC behind the LiDAR, kept below the spacer height, or off the
  plate
- label LiDAR forward direction on the plate
- v0.2 GNSS antenna on a rigid 400 mm rear mast, about 140 mm behind plate
  center

The spacer and mast values come from
[hardware/mount-study-v0.md](mount-study-v0.md). Without the spacer, a mini PC
behind the LiDAR hides about 3.6% of the FOV. A mast under about 365 mm puts
the antenna inside the LiDAR's +52° upper FOV edge.

Avoid:

- sealed boxes
- flexible plastic plates
- hand-held capture for mapping data
- zip ties as the only structural mount
- hidden wiring that cannot be inspected in the field

## Coordinate Convention

Define a simple rig frame before recording:

```text
rig_base:
  x forward
  y left
  z up
```

Record the assumed transform. Nominal values for the recommended layout:

```text
rig_base -> lidar_link: x 0.090  y 0.000  z 0.085  roll 0  pitch 0  yaw 0
rig_base -> gnss_link:  x -0.140 y 0.000  z 0.415  roll 0  pitch 0  yaw 0  (v0.2)
```

`rig_base` is the plate top center. The `lidar_link` z value assumes a 45 mm
optical center above the LiDAR base: confirm it from the Mid-360S manual and
re-measure on the built rig.

For v0.1, a measured tape-and-angle estimate is acceptable. Replace it with a
calibrated extrinsic after the first mapping loop works.

## Power Architecture

Minimum v0.1:

```text
12 V DC supply or battery
  -> fuse
  -> switch
  -> Mid-360S power input
```

Recommended design target:

- 12 V nominal supply
- at least 2 A available to the LiDAR branch
- inline fuse close to the supply
- switch or disconnect point
- strain relief on the power cable
- clear polarity labeling

Do not connect power wiring based on memory. Confirm connector and polarity from
the current Mid-360S manual and the purchased cable before applying power.

## Network Architecture

Minimum v0.1:

```text
Mid-360S Ethernet -> dedicated host Ethernet port
```

Recommended:

- dedicated wired Ethernet interface for the LiDAR
- static host IP
- no Wi-Fi bridge in the LiDAR data path
- firewall rules checked if discovery fails
- record host IP and LiDAR IP in the dataset notes

The Livox ROS driver examples use Mid-360-style host and LiDAR IP configuration.
Treat the exact IPs as setup parameters, not product constants.

## Recorder Requirements

Use an existing laptop or mini PC first.

Minimum:

- Ubuntu environment suitable for ROS 2
- wired Ethernet
- SSD/NVMe storage
- enough free disk for raw pointcloud bags
- terminal access for diagnostics

Useful checks:

```bash
ip addr
ethtool <lidar_interface>
df -h
free -h
top
```

## First Assembly Steps

1. Mount Mid-360S to the plate.
2. Add power cable strain relief.
3. Add Ethernet cable strain relief.
4. Label forward direction and frame assumption.
5. Configure host Ethernet.
6. Confirm LiDAR discovery with the driver or Livox viewer.
7. Confirm ROS 2 pointcloud topic.
8. Record a 60 second stationary bag.
9. Record a 60 second slow-walk or cart bag.
10. Run timing audit on both bags.

## First Field Test

Do not start with a complex route.

Use:

- static indoor test
- short outdoor walking loop
- one repeated route
- no camera
- no GNSS until LiDAR capture is stable

Record:

- hardware photo
- mount orientation
- power source
- host IP
- LiDAR IP
- driver config
- ROS 2 topic list
- timing audit output
