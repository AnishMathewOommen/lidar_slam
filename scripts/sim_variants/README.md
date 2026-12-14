# Simulated variants: regression tests with an exact ground truth

A recorded drive replays one path. Simulated variants add the same place driven 1 m to either side, with the
LiDAR scans rendered from a Gaussian splat of the place, so every variant's ground truth is known exactly (the
simulator chose the poses). `check_variants.py` maps each variant with the ROS-free `python3 -m lidarslam map` and
judges its odometry ATE against that truth; `.github/workflows/sim-variants.yml` runs it nightly.

## What it catches, and what it does not

KITTI 0018 segment e (about 300 m, 190 scans at 5 Hz), RobotNativeEngine example 165 with `--planar-depth --ground
--ground-snap 0.5`, odometry `bench_report/data/long_term_2026-11/rko_lio_kitti_raw.yaml`:

| variant | odometry ATE | optimized ATE |
|---|---:|---:|
| recorded path (d0) | 0.317 m | 0.296 m |
| 1 m left (d+1) | 0.315 m | 0.288 m |
| 1 m right (d-1) | 0.346 m | 0.328 m |

Runs are deterministic (a repeat gives the same ATE to the millimetre), so any change shows. Injected regressions on
d0: ICP `max_iterations` 50 -> 2 gives 1.685 m (caught); a 2-degree yaw error in the LiDAR extrinsic gives 0.308 m and
`voxel_size` 1.0 gives 0.256 m (not caught). The splat's own geometry error (scans land 0.13 m off the real place;
`bench_report/data/kitti_splat_lidar_2026-12/`) sets a floor of about 0.3 m: the variants catch gross regressions and
show every change, but a small one needs a human to judge.

## Files

- `shift_poses.py IN.tum OUT.tum D`: the poses moved D m sideways (the truth).
- `variant_bag.py SRC_BAG SIM_DIR OUT_BAG`: a rosbag2 of the simulated scans plus the source bag's IMU. The IMU is the
  recorded one: 1 m sideways it misses the lever-arm term of the turns (about 0.1 m/s^2 at 0.3 rad/s).
- `ate_exact.py TRUTH_LIDAR.tum EST_BASE.tum [extrinsic]`: SE(3)-aligned ATE against the truth.
- `check_variants.py CONTRACT.json BAG_ROOT OUT_DIR`: the test; contract `configs/sim_variants/kitti0018_e_v1.json`.
- `make_variants.sh SPLAT GROUND POSES SOURCE_BAG OUT_DIR [D ...]`: builds the archive (needs RobotNativeEngine example
  165, visloc-rs `gsplat_render_server` and a Vulkan device; lavapipe on a CPU takes about 2.5 min per variant).

## Data and license

The KITTI variants are derived from KITTI raw data (CC BY-NC-SA 3.0, Geiger et al., "Vision meets Robotics: The
KITTI Dataset", IJRR 2013): non-commercial use only, with attribution, and shared alike. The archive is not in this
repository; the workflow downloads it from the repository variable `SIM_VARIANTS_URL` and checks it against the
contract's sha256. For commercial use, build variants from your own recordings with `make_variants.sh`.
