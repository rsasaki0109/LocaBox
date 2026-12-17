# Design Decisions

This file records decisions, rejected alternatives, and tradeoffs.

## D-0001: Implementation-first development

Decision:
Start with concrete pipelines and benchmark them before adding large abstractions.

Reason:
LocaBox needs to converge on real-world behavior. Generic architecture before
measurement would slow down learning.

Rejected alternatives:

- large plugin system at repository start
- generic sensor abstraction layer before real sensor integration
- enterprise-style service decomposition

Tradeoff:
Some early code may be replaced after benchmarks reveal the correct shape.

## D-0002: Algorithm MVP starts from rosbag replay

Decision:
The algorithm MVP starts with recorded data replay before full live deployment.
Capture Hardware v0 is responsible for producing those recordings.

Reason:
Replay makes localization, mapping, timing checks, and benchmark comparisons
repeatable.

Rejected alternatives:

- live-only bringup
- simulator-only development

Tradeoff:
Replay success does not prove field robustness. Field tests must follow quickly.

## D-0003: Jetson Orin-class compute, no custom SoC

Decision:
Assume NVIDIA Jetson Orin-class compute for the first hardware target.

Reason:
The differentiator is not custom silicon. It is synchronization, integration,
deployment reliability, and measured localization/mapping behavior.

Rejected alternatives:

- custom SoC
- custom accelerator-first architecture

Tradeoff:
Power, thermal, and I/O constraints must be handled within the chosen compute
platform.

## D-0004: RViz first, dashboard later

Decision:
Use RViz and static benchmark plots first.

Reason:
ROS 2 visualization already solves the immediate need for trajectory, TF,
pointcloud, and diagnostics visibility.

Rejected alternatives:

- custom dashboard before pipelines exist
- black-box CLI-only appliance behavior

Tradeoff:
Operator UX will be rough until real field workflows justify a dedicated UI.

## D-0005: Directories appear when artifacts exist

Decision:
Do not create every future module directory at the start.

Reason:
Empty directories create fake structure and encourage premature modularity.

Rejected alternatives:

- full tree with placeholders for hardware, firmware, drivers, localization,
  mapping, visualization, deployment, and scripts

Tradeoff:
The repository looks smaller at first, but each new directory will have a clear
reason to exist.

## D-0006: Timing audit starts with rosbag2 storage timestamps

Decision:
The first timing utility reads rosbag2 SQLite `messages.timestamp` values without
decoding message payloads.

Reason:
This gives a useful per-topic timing report with only the Python standard
library and no ROS 2 runtime dependency.

Rejected alternatives:

- decode every message type before producing any timing benchmark
- introduce a custom bag parser abstraction immediately

Tradeoff:
Storage timestamps do not prove original sensor header timestamp quality. Header
timestamp auditing should be added after message decoding is needed for the next
localization or mapping step.

## D-0007: Build capture hardware before localization MVP

Decision:
Prioritize Capture Hardware v0 before deeper localization and mapping
implementation.

Reason:
LocaBox needs real sensor data. Without a reliable recording kit, benchmark
results can be dominated by bad wiring, unstable power, timestamp ambiguity,
thermal throttling, packet loss, or weak sensor mounting.

Rejected alternatives:

- start from public datasets only
- start from simulator-only data
- design final appliance hardware before field capture requirements are known

Tradeoff:
This delays algorithm work slightly, but it makes the later algorithm work
grounded in repeatable field data.

## D-0008: No-hardware work is tooling validation only

Decision:
When real sensors are unavailable, use synthetic rosbag2-like timing bags only to
validate tooling and artifact flow.

Reason:
This keeps implementation moving without pretending that synthetic timestamps
prove localization, mapping, synchronization, or appliance robustness.

Rejected alternatives:

- block all work until sensors arrive
- tune localization and mapping behavior on synthetic timing data

Tradeoff:
Tooling can progress, but product confidence still requires real sensor data.

## D-0009: Budget hardware starts Mid-360S first

Decision:
Budget Capture Hardware v0 starts with Livox Mid-360S and an existing laptop or
mini PC. ZED-F9P GNSS is the next addition. Jetson, standalone IMU, camera,
CAN-FD, and enclosure are deferred.

Reason:
The fastest low-cost path to real LocaBox evidence is a stable 3D LiDAR rosbag.
Mid-360S gives the project mapping data without forcing early embedded compute,
high-end IMU, camera timing, or enclosure work.

Rejected alternatives:

- buy Jetson before the sensor data loop works
- buy a high-end standalone IMU before LiDAR/GNSS baselines exist
- include camera in the first hardware build
- start with a sealed appliance enclosure

Tradeoff:
The first hardware loop is LiDAR-centric and will not prove full GNSS/IMU
fusion. That is acceptable because stable real LiDAR bags unlock mapping and
timing work immediately.

## D-0010: First rig is open-plate, not enclosed

Decision:
The first Mid-360S hardware build uses an open rigid plate or frame instead of a
sealed enclosure.

Reason:
The early build needs visible wiring, easy remounting, power debugging, Ethernet
debugging, thermal observation, and fast iteration.

Rejected alternatives:

- sealed appliance box as the first build
- custom carrier or power PCB
- hidden internal wiring before field failures are understood

Tradeoff:
The rig is less polished and less weather-resistant, but it is much easier to
debug and modify during first capture tests.

## D-0011: LiDAR on a 40 mm spacer, antenna on a 400 mm rear mast

Decision:
Mount the Mid-360S level on a 40 mm rigid spacer near the plate center front.
For v0.2, put the GNSS antenna on a 400 mm rear mast. Details and numbers are in
`hardware/mount-study-v0.md`.

Reason:
A geometry check of the rig model showed that a mini PC behind the LiDAR hides
about 3.6% of the LiDAR FOV, all of it in the near-ground band. A 200 mm antenna
mast puts the antenna inside the +52° upper FOV edge. With the spacer and the
taller mast, self-occlusion drops to about 0.9%.

Rejected alternatives:

- LiDAR directly on the plate with the recorder behind it
- short antenna mast inside the LiDAR FOV
- forward tilt for v0.1: it gains near-ground coverage in front but loses the
  rear and adds a nonzero extrinsic pitch before any data shows it is needed

Tradeoff:
The spacer raises the LiDAR and makes the minimum mast height grow. A 400 mm
mast must be rigid or it adds vibration. The model's FOV and optical center are
approximate, so re-check against the real parts.

## D-0012: No hardware for now; public datasets first

Decision:
Do not buy Capture Hardware v0 for now. Milestone 1 is deferred. The real-data
path starts with public datasets that use a Mid-360-class LiDAR and have ground
truth. They are converted to LocaBox topics, then audited and evaluated with the
same scripts a real LocaBox bag would use.

Reason:
Buying the hardware is not possible at this time. The mapping, localization, and
evaluation tooling can still be built against real sensor data. D-0009 to D-0011
stay valid for when hardware is bought.

Rejected alternatives:

- wait for hardware before any real-data work
- tune on the Rig 3D sim bag instead of real data (D-0008 still applies)

Tradeoff:
Public datasets have their own sensor layout, time sync, and topic names. Results
on them do not show how the LocaBox rig, power, or thermal design behaves. LocaBox
timing and mounting claims stay unproven until a LocaBox rig records data.

## D-0013: Loosely coupled GNSS + LIO fusion with gating

Decision:
The first fusion baseline keeps the LIO (FAST-LIO) unchanged. It estimates one
drifting 6-DoF transform from the odometry frame to the map with an error-state
Kalman filter. RTK fixes update it. Each fix must pass a chi-square gate. After
an outage, several fixes must also agree with each other through the
odometry. Yaw drifts with distance; roll and pitch barely do.

Reason:
E-0004 showed LIO alone drifts in open areas and E-0002 showed RTK fixes can be
wrong. This design fixes the drift (E-0005) with a few hundred lines of
standard-library Python, keeps the LIO a replaceable component, and works with
any odometry that publishes a pose.

Rejected alternatives:

- tightly coupled GNSS in the LIO filter: more accurate in principle, but it
  forks the LIO code before a baseline exists
- trusting the receiver's fix flag: E-0002 and E-0005 show it is not enough
- pose-graph smoothing: better offline numbers, but LocaBox needs an online pose first

Tradeoff:
The odometry is not corrected by GNSS, so LIO map drift stays in the map. A
constant-bias false fix after a long outage can still get in.


## D-0014: Map-based localization by scan-to-map ICP on the LIO odometry

Decision:
The map is built offline from the FAST-LIO scans placed with the fused
GNSS + LIO poses (D-0013), so it is georeferenced. A later run is localized
on it by point-to-plane ICP of each scan against the planar part of the
map. The LIO odometry gives the prediction. A match is used only if enough
points fit and the correction is small. Otherwise the odometry carries the
pose. GNSS gives only the start position. A yaw search finds the heading.

Reason:
It reuses the LIO and the map tooling, needs no GNSS indoors, and E-0007 shows
it reaches the fusion's accuracy (about 0.1 m) with a single fix. It is a few
hundred lines of numpy and scipy and runs faster than real time.

Rejected alternatives:

- NDT matching: needs tuning the cell size to the scene. Point-to-plane on
  planar map points is enough in built environments.
- relocalizing inside FAST-LIO with a loaded map: ties localization to one LIO
  implementation
- global place recognition (scan context and similar): not needed while a
  start fix or a given start pose exists

Tradeoff:
The map error (fusion error plus LIO drift where there was no GNSS) passes
straight into the localization. A corrected scan does not correct the odometry
itself, and a wrong match that passes the gates moves the frame by up to
0.5 m and 3°. The planar filter also removes useful structure in vegetated
areas.
