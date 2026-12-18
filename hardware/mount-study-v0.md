# Mount Study v0

Where to put the Mid-360S, the recorder, and the GNSS antenna on the open plate
so the LiDAR does not spend its field of view looking at the rig.

This is a geometry study on a model, done before buying mount parts. Re-run it
with measured part dimensions once the parts are on the bench.

## Method

- Model: `site/js/rig/model.js` (same geometry as the
  [Rig 3D page](https://rsasaki0109.github.io/LocaBox/)).
- Check: `fovCheck()` casts rays from the LiDAR origin over the FOV on a
  1° grid, weights each ray by cos(elevation) so the band is measured by solid
  angle, and records which rig part each ray hits first.
- LiDAR FOV: 360° × −7°…+52° (Mid-360 class, approximate).
- LiDAR origin: base center + 45 mm. This optical center height is a model
  assumption: confirm it from the Mid-360S manual.
- Plate 320 × 220 mm. LiDAR base center at x = +90 mm.
- Recorder modeled as a 117 × 112 × 51 mm mini PC at x = −60 mm.
- Antenna mast: 12 mm rod at x = −140 mm. Antenna modeled as a 68 mm diameter
  puck.
- Mount height for ground coverage: 1.0 m unless stated.

To reproduce, open the Rig 3D page (`site/index.html`) and change the Rig build controls. The FOV check
panel uses the same function.

## Results

### Self-occlusion (LiDAR level, v0.2 rig)

Share of the LiDAR FOV that hits the rig itself:

| Recorder | Spacer | Mast | Self-occluded | Main blockers | Antenna clear of FOV |
| --- | --- | --- | --- | --- | --- |
| on plate | 0 mm | 200 mm | 4.8% | recorder 3.6%, antenna 0.7%, mast 0.5% | no (36°) |
| on plate | 0 mm | 400 mm | 4.3% | recorder 3.6%, mast 0.7% | yes (58°) |
| on plate | 20 mm | 400 mm | 1.7% | recorder 1.0%, mast 0.8% | yes (57°) |
| on plate | 30 mm | 400 mm | 1.0% | mast 0.8%, recorder 0.2% | yes (56°) |
| on plate | **40 mm** | **400 mm** | **0.9%** | mast 0.8%, antenna 0.1% | **yes (55°)** |
| on plate | 80 mm | 400 mm | 1.1% | mast 0.8%, antenna 0.3% | no (51.6°) |
| off plate | 0 mm | 350 mm | 1.0% | mast 0.8%, antenna 0.1% | yes (54°) |
| off plate | 0 mm | 400 mm | 0.8% | mast 0.8% | yes (58°) |

The angle in the last column is the antenna's elevation as seen from the LiDAR.
It must exceed the +52° upper FOV edge.

Findings:

- **The recorder is the largest blocker.** A mini PC behind the LiDAR sits in
  the low, rear part of the FOV. It hides 3.6% of the FOV, and that is the
  near-ground band that LiDAR odometry relies on.
- **A 30 to 40 mm spacer under the LiDAR removes the recorder from the FOV.**
  With the spacer, the recorder can stay on the plate. Moving the recorder off
  the plate gives the same result without a spacer.
- **A 200 mm antenna mast puts the antenna inside the FOV.** The antenna must
  appear above +52° from the LiDAR. Minimum mast height to clear it:

  | Spacer | Minimum mast |
  | --- | --- |
  | 0 mm | 325 mm |
  | 20 mm | 345 mm |
  | 40 mm | 365 mm |
  | 60 mm | 385 mm |
  | 80 mm | 405 mm |

- **The mast rod always costs about 0.8%.** A rear mast is a thin vertical
  slice through the FOV, whatever its height. A thinner rod or a side-mounted
  mast would reduce it. That is not worth more complexity for v0.

### Ground blind radius (40 mm spacer)

The LiDAR's lowest ray (−7°) only reaches the ground beyond this distance:

| Mount height | Pitch 0° | Pitch 5° front / rear | Pitch 10° front / rear |
| --- | --- | --- | --- |
| 0.8 m | 7.2 m | 4.2 m / 25.3 m | 2.9 m / never |
| 1.0 m | 8.8 m | 5.1 m / 31.1 m | 3.6 m / never |
| 1.5 m | 12.9 m | 7.5 m / 45.4 m | 5.2 m / never |

"Pitch" is nose-down tilt. Level mounting sees no ground within about 9 m at
1 m height. Tilting it buys forward ground coverage but loses the rear and
makes the extrinsic pitch nonzero.

## Decision

For Capture Rig v0.1 / v0.2:

| Item | Value |
| --- | --- |
| LiDAR position | plate center front, base center at x = +90 mm, y = 0 |
| LiDAR spacer | 40 mm rigid spacer (aluminum block or four standoffs) |
| LiDAR pitch | 0° (level) |
| Recorder | may stay on the plate behind the LiDAR, below the spacer height |
| GNSS antenna (v0.2) | rear mast at x = −140 mm, 400 mm tall, rigid rod |
| Mount height | 0.8 to 1.0 m, measured and recorded per dataset |

Expected result: 0.9% self-occlusion, and the antenna sits 3° above the FOV
edge.

Nominal extrinsics (tape-measure values to replace with calibration):

```text
rig_base -> lidar_link: x 0.090  y 0.000  z 0.085  roll 0  pitch 0  yaw 0
rig_base -> gnss_link:  x -0.140 y 0.000  z 0.415  roll 0  pitch 0  yaw 0
```

`lidar_link` z = 40 mm spacer + 45 mm assumed optical center.

Not decided here: forward tilt. Keep level for the first bags. Revisit tilt only
if the first recordings show that near-ground coverage limits odometry.

## Caveats

- FOV limits, optical center height, and antenna size are approximations.
  Recheck them against the actual Mid-360S manual and the purchased antenna.
- The check uses rig geometry only. Cables, the mount stub, and the cart are
  not modeled as occluders.
- A 400 mm mast must not wobble. Use a rigid rod, at least 12 mm aluminum or
  carbon, clamped at the plate. Check it in the first stationary bag.
