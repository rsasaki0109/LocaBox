# Capture Hardware v0 BOM Template

This is a bill-of-materials template, not a final approved parts list. Fill it
with the actual first kit parts before recording field data.

Avoid custom hardware in v0 unless a field capture failure proves it is needed.

## Compute

- Selected part:
- Reason:
- OS image:
- ROS 2 distro:
- Power input:
- Notes:

Requirements:

- enough CPU for drivers and rosbag recording
- enough I/O for LiDAR, GNSS, IMU, and optional camera
- NVMe or equivalent high-write storage
- thermal behavior observable during recording

## Storage

- Selected part:
- Capacity:
- Interface:
- Filesystem:
- Sustained write test result:
- Notes:

Requirements:

- sustained write rate above expected sensor load
- enough capacity for raw LiDAR and camera captures
- clear offload procedure

## GNSS

- Selected receiver:
- Firmware:
- Antenna:
- PPS output:
- Data interface:
- ROS 2 driver:
- Notes:

Requirements:

- PPS available
- fix quality visible
- raw status or covariance visible
- antenna mounting documented

## IMU

- Selected part:
- Firmware:
- Interface:
- ROS 2 driver:
- Timestamp source:
- Mounting:
- Notes:

Requirements:

- rigid mounting
- documented axis convention
- stable rate
- saturation status or diagnostics when available

## LiDAR

- Selected part:
- Firmware:
- Interface:
- ROS 2 driver:
- Timestamp source:
- Mounting:
- Notes:

Requirements:

- dedicated Ethernet path
- packet loss visibility when available
- stable point rate
- extrinsic assumptions documented

## Camera

- Selected part:
- Interface:
- ROS 2 driver:
- Trigger:
- Timestamp source:
- Mounting:
- Notes:

Requirements:

- optional for v0
- include only if recording remains stable
- hardware trigger preferred later

## Timing

- PPS wiring:
- PTP wiring:
- Compute time source:
- Verification command:
- Notes:

Requirements:

- timestamp provenance recorded per topic
- PPS/PTP state observable
- failure state visible in diagnostics or field notes

## Power

- Input source:
- DC/DC converter:
- Fuse:
- Shutdown path:
- Notes:

Requirements:

- stable recording under load
- brownout behavior understood
- safe shutdown procedure

## Mechanical

- Mounting plate:
- Sensor brackets:
- Cable strain relief:
- Weather protection:
- Notes:

Requirements:

- rigid sensor geometry
- repeatable mounting
- cable movement minimized

