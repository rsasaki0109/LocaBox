# Power and Network Plan v0

This document defines the first power and Ethernet plan for the Mid-360S capture
rig.

## Power Plan

Target:

```text
12 V source -> fuse -> switch -> Mid-360S
```

Design rules:

- size the LiDAR branch for at least 14 W plus margin
- use a fuse close to the source
- label polarity
- add strain relief
- keep power and Ethernet cables mechanically secure
- verify voltage at the LiDAR cable before connecting the sensor

Suggested starting point:

| Item | Starting choice |
| --- | --- |
| Supply voltage | 12 V nominal |
| LiDAR branch current budget | 2 A or more |
| Fuse | inline fuse on LiDAR branch |
| Switch | simple inline DC switch or disconnect |
| Connector | match purchased Mid-360S cable |

Do not solder or crimp final power wiring until the purchased cable is in hand.

## Power Bringup Checklist

Before connecting Mid-360S:

- confirm supply voltage with a multimeter
- confirm polarity
- confirm fuse is installed
- confirm switch works
- inspect cable strain relief
- confirm no exposed conductors

After connecting Mid-360S:

- check for abnormal heat
- check for reconnects
- check driver warnings
- record power source and voltage in dataset notes

## Network Plan

Target:

```text
Mid-360S -> Ethernet cable -> dedicated laptop/mini PC Ethernet port
```

Design rules:

- use wired Ethernet only for LiDAR data
- use a dedicated interface if available
- configure static IP on the host interface
- keep Wi-Fi separate from the LiDAR data path
- record host and LiDAR IP addresses
- record driver JSON/config path

## Network Bringup Checklist

Before running ROS 2:

```bash
ip addr
ip route
```

If available:

```bash
ethtool <lidar_interface>
```

Record:

- host interface name
- host IP
- LiDAR IP
- link speed
- driver config file
- firewall state if discovery fails

## Failure Patterns

Likely power failures:

- wrong polarity
- undervoltage under load
- loose connector
- no fuse
- cable movement during capture

Likely network failures:

- host IP does not match driver config
- wrong Ethernet interface
- firewall blocks discovery or data ports
- multiple NICs confuse driver config
- laptop power saving disables Ethernet

