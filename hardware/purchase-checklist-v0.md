# Purchase Checklist v0

This checklist is for the first Mid-360S-based LocaBox capture rig.

Use `hardware/purchase-shortlist-v0.md` for current candidate parts, URLs, and
purchase blockers.

## Buy First

| Item | Purpose | Status |
| --- | --- | --- |
| Livox Mid-360S | first 3D LiDAR sensor | TODO |
| Livox 3-wire aviation connector | required wiring | TODO |
| Ethernet cable | LiDAR data path | TODO |
| 12 V DC supply or battery path | LiDAR power | TODO |
| inline fuse holder and fuses | power protection | TODO |
| inline DC switch or disconnect | controlled power | TODO |
| aluminum plate or rigid frame | sensor mount | TODO |
| fasteners / brackets | mount Mid-360S | TODO |
| 40 mm LiDAR spacer (block or 4 standoffs) | lift LiDAR FOV clear of the recorder, see `mount-study-v0.md` | TODO |
| cable ties / clamps | strain relief | TODO |
| labels / tape | frame and cable labels | TODO |

## Use Existing

| Item | Purpose | Status |
| --- | --- | --- |
| laptop or mini PC | recorder | TODO |
| SSD/NVMe storage | rosbag storage | TODO |
| ROS 2 environment | driver and recording | TODO |
| network tools | IP and link debugging | TODO |

## Buy Second

| Item | Purpose | Status |
| --- | --- | --- |
| ZED-F9P board | GNSS/PPS experiments | DEFER |
| GNSS antenna | GNSS reception | DEFER |
| antenna cable | GNSS mounting | DEFER |
| 400 mm rigid antenna mast (≥12 mm rod) + plate clamp | keep antenna above LiDAR +52° FOV edge | DEFER |
| USB/UART cable | GNSS data path | DEFER |

## Do Not Buy Yet

| Item | Reason |
| --- | --- |
| Jetson Orin | defer until capture loop works |
| standalone high-end IMU | defer until benchmark evidence requires it |
| camera | defer timing and bandwidth complexity |
| CAN-FD hardware | not needed for first LiDAR bags |
| sealed enclosure | open rig is easier to debug |
| custom PCB | no proven need yet |

## Before Ordering

Confirm:

- Mid-360S package includes or excludes the cable needed for power/Ethernet
- cable connector type and pinout in the current manual
- power supply can provide 12 V and at least 2 A for the LiDAR branch
- return policy
- delivery date
- available power supply
- host computer has wired Ethernet or a reliable USB Ethernet adapter
