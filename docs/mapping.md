# Point Cloud Map And Map-Based Localization

Two steps on top of the LIO baseline (`docs/lio-baseline.md`) and the GNSS +
LIO fusion:

1. **Map:** place every FAST-LIO scan with the fused, georeferenced pose and
   voxel the result into one PCD (`scripts/build_map.py`).
2. **Localize:** on a later run, match each scan to that map with
   point-to-plane ICP. The odometry predicts each pose, and only one GNSS fix
   is used, at the start (`scripts/localize_on_map.py`, D-0014).

![Construction site map with both runs](images/map-localization-construction.png)

Both scripts need numpy, and the localizer also needs scipy
(`pip install numpy scipy`).

## Record Scans

The map needs the deskewed scans. FAST-LIO publishes them as
`/cloud_registered_body` (IMU frame, same stamps as `/Odometry`) when scan
output is on. `configs/fast_lio/mid360_rtkslam_scans.yaml` is the baseline
config with only that switch changed.

```bash
ROS_PYTHON=/usr/bin/python3.12 scripts/run_lio_on_bag.sh --bag data/rtk-slam/$s \
  --ws ~/lio_ws --config configs/fast_lio/mid360_rtkslam_scans.yaml \
  --out $run --record-topic /cloud_registered_body
```

`$run/odom_bag` then holds `/Odometry` and the scans, about 1 GB per 10 min.

The output can change from run to run when the machine is busy, probably
because scans are dropped. A run on construction_seq1 made while a 13 GB
download was going had 24 fewer poses than E-0004.
Construction_seq2, run on an idle machine, matched E-0004 exactly. Run the
fusion again on the new `trajectory.tum` before building the map, because
the map needs poses with the same stamps as the scans.

## Build A Map

```bash
python3 scripts/fuse_gnss_odom.py $run/trajectory.tum $run/gnss.lla --origin $origin \
  --antenna-lever 0.023 -0.023 0.090 --out $run/fused/fused.tum
python3 scripts/build_map.py $run/odom_bag --poses $run/fused/fused.tum --origin $origin \
  --out maps/generated/$s.pcd
```

Output: `maps/generated/$s.pcd` (binary, x y z float32, ENU metres around `--origin`)
and `maps/generated/$s.json` (origin, voxel size, inputs, bounds). Defaults: 10 cm
voxels, points from 1 to 60 m. Scans before the fusion starts (the first 10 m
of fixes) have no pose and are skipped. One sequence takes about 1 min and
gives 2 to 2.5 million points (25 to 30 MB).

The map inherits the fusion error. In the construction hall that error is
mostly vertical (E-0005).

## Localize On A Map

```bash
python3 scripts/localize_on_map.py $run2/odom_bag --odom $run2/trajectory.tum \
  --map maps/generated/$s.pcd --init-fixes $run2/gnss.lla --out $run2/localized
python3 scripts/eval_checkpoints.py $run2/localized/localized.tum $E/ground_truth/$s2.csv \
  --origin <map origin> --utm-zone 32 --height-offset 48.22 --lever -0.073 -0.023 -0.172
```

How it works:

- **Map:** reduced to 20 cm voxels. Only planar neighbourhoods (smallest
  eigenvalue below 5 % of the sum, k = 10) are kept, with their normals.
  Trees and clutter drop out.
- **Start:** the first fix gives the position. Ten scans are merged through
  the odometry, and a yaw search in 10° steps runs ICP from each heading with
  a shrinking correspondence distance (3, 1.5, 0.75 m). The best inlier ratio
  wins. `--init-pose X Y Z YAW_DEG` replaces this when there is no GNSS.
- **Tracking:** each scan is reduced to 0.5 m voxels and at most 1500 points.
  Point-to-plane ICP (Huber 0.1 m, up to 10 iterations, 1 m correspondences)
  starts from the odometry prediction.
- **Gate:** a match is used only if at least 40 % of the points are inliers
  (within 0.2 m of a plane) and the correction is at most 0.5 m and 3°.
  Otherwise the odometry carries the pose.

Each output pose uses only earlier data. Python runs at about 6× real time on
4 cores (92 s for a 605 s sequence).

Outputs: `localized.tum` (body pose in the map's ENU frame), `scans.csv` (per
scan: used, inlier ratio, residual RMS, correction size) and `localized.json`
(start search result, counts, parameters).

## Results (E-0007)

The two construction sequences cover the same site, so each was localized on
the other's map. 3D RMSE at the 16 checkpoints (horizontal in brackets):

| Run, map | LIO, 60 s GNSS start-up | GNSS + LIO fusion | map localization, 1 fix |
| --- | --- | --- | --- |
| Construction 2 on the Construction 1 map | 0.136 m (E-0004) | 0.106 m (0.058) | **0.098 m (0.047)** |
| Construction 1 on the Construction 2 map | 0.269 m | 0.309 m (0.077) | **0.236 m (0.100)** |
| Construction 1 without MS0004 | 0.109 m | 0.075 m (0.044) | 0.099 m (0.064) |

On Construction 1 the error is dominated by checkpoint MS0004 (0.8 to 1.2 m,
mostly vertical). Every method shows it, including both FAST-LIO-SAM
trajectories from the paper (0.73 and 0.97 m). The same mark in
Construction 2 gives 0.12 m. The rig was most likely not on the mark at that
timestamp in Construction 1.

## Web Viewer

`site/map.html` (on GitHub Pages) shows both runs in 3D with playback, match
quality and per-checkpoint errors. Its data in `site/assets/map/` is written by
`scripts/export_map_view.py` from the map, the localizer output and the
`eval_checkpoints.py` results, with the map reduced to 25 cm voxels.
