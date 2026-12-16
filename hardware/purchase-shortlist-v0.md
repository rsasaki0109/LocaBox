# Purchase Shortlist v0

This is the concrete purchase shortlist for building the first Mid-360S-based
LocaBox capture rig.

Date checked: 2026-05-22

Cost summary: `hardware/cost-plan-v0.md`

## First Order

Buy these first. Without these, the LiDAR capture rig cannot be assembled.

| Item | Candidate | Why | Status |
| --- | --- | --- | --- |
| 3D LiDAR | Livox Mid-360S | first real mapping sensor | SELECTED |
| Power/communication cable | Livox 3-wire aviation connector | required wiring | MUST CONFIRM |
| Power supply | 12 V DC supply, 2 A or more | covers 14 W self-heating peak with margin | SELECT |
| Protection | inline fuse holder + fuse | protects LiDAR branch | SELECT |
| Power control | inline DC switch or disconnect | controlled power during bringup | SELECT |
| Ethernet | wired Ethernet cable | LiDAR data path | SELECT |
| Mount | aluminum plate or rigid frame | stable LiDAR geometry | SELECT |
| Strain relief | cable clamps / ties / fasteners | prevent cable motion during capture | SELECT |

## Mid-360S Notes

Candidate:

- Livox Mid-360S
- Official Japanese listed price observed: 83,600 JPY

Key constraints:

- 9 to 27 V DC power input
- 6.5 W typical power
- 14 W peak during cold self-heating
- 100 BASE-TX Ethernet
- IEEE 1588-2008 PTPv2 and GPS synchronization support
- built-in ICM40609 IMU

Purchase blocker:

- Confirm whether the seller includes the Livox 3-wire aviation connector.
- If not included, buy the cable in the same order.

NEXTY's Mid-360S setup article says the package includes the main unit and small
accessories, but the 3-wire aviation connector and power adapter are not
included. Treat the cable as a required separate item unless the seller clearly
states otherwise.

## Cable

Candidate:

- Livox 3-wire aviation connector for Mid-360 / Mid-360S

Purpose:

- M12 aviation connector to LiDAR
- power wire breakout
- Ethernet breakout
- function line breakout

Decision:

- Do not attempt a custom cable for first bringup.
- Buy the official or dealer-confirmed cable.
- Verify connector and polarity before applying power.

## Power

Candidate:

- 12 V DC supply or battery path
- at least 2 A available for the LiDAR branch

Reason:

- Mid-360S typical power is 6.5 W.
- Mid-360S can reach 14 W during low-temperature self-heating.
- 12 V / 2 A gives 24 W available before downstream losses.

Also buy:

- inline fuse holder
- spare fuses
- inline switch or disconnect
- screw terminal or DC jack compatible with the cable breakout
- heat shrink or insulation

## Mount

Candidate:

- 3 mm to 5 mm aluminum plate
- Mid-360S bracket or simple rigid adapter
- 40 mm rigid spacer under the LiDAR (aluminum block or standoffs; confirm the
  Mid-360S mounting thread from the manual)
- M3 fasteners as needed
- cable clamps
- v0.2: 400 mm rigid antenna mast (12 mm or thicker rod) and a plate clamp

Spacer and mast sizes come from `hardware/mount-study-v0.md`.

Reason:

- open plate is easier to debug than enclosure
- aluminum helps stiffness and heat spreading
- LiDAR orientation can be labeled directly on the plate

## Use Existing

Use existing parts where possible:

- laptop or mini PC
- SSD/NVMe storage
- wired Ethernet port or reliable USB Ethernet adapter
- Ubuntu + ROS 2 environment
- multimeter
- basic hand tools

## Second Order

Buy after Mid-360S capture works:

| Item | Candidate | Why | Status |
| --- | --- | --- | --- |
| GNSS | SparkFun GPS-RTK2 ZED-F9P or equivalent | GNSS/PPS/RTK experiments | DEFER |
| GNSS antenna | multiband active antenna | required for ZED-F9P | DEFER |
| GNSS cable | antenna cable + USB/UART | data and antenna path | DEFER |

SparkFun lists the GPS-RTK2 ZED-F9P board at 259.95 USD and describes USB-C,
UART, I2C, SPI, and U.FL antenna connectivity. This is a good v0.2 candidate,
but it should not block the first LiDAR build.

## Do Not Buy Yet

- Jetson Orin
- standalone high-end IMU
- camera
- CAN-FD hardware
- sealed enclosure
- custom PCB

## Ordering Checklist

Before ordering:

- confirm Mid-360S seller
- confirm cable inclusion
- confirm cable SKU if separate
- confirm power supply voltage and current
- confirm connector strategy from cable breakout to 12 V supply
- confirm return policy
- confirm delivery date
- confirm laptop has wired Ethernet path

## Sources

- Livox Mid-360S product page: https://www.livoxtech.com/jp/mid-360s
- Livox Mid-360S specs: https://www.livoxtech.com/mid-360s/specs
- Livox Mid-360S support: https://www.livoxtech.com/support/mid-360s
- NEXTY Mid-360S setup article: https://www.nexty-ele.com/technical-column/livox_12
- Livox dealer page by Symphotony: https://www.symphotony.com/lidar/livox/mid-360/
- SparkFun GPS-RTK2 ZED-F9P: https://www.sparkfun.com/sparkfun-gps-rtk2-board-zed-f9p-qwiic-gps-15136.html
