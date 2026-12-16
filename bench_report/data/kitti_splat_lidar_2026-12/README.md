# KITTI 0018: a LiDAR simulated from Gaussian splats, checked by this SLAM (2026-11 .. 2026-12)

Lab notebook of the study behind RobotNativeEngine's example 165 (`docs/KITTI_SPLAT_DRIVE.md`): Velodyne scans
rendered from seven segment splats of KITTI raw 2011_09_30_drive_0018 (visloc-rs `gsplat_render_server`), mapped with
`python3 -m lidarslam map` (rko_lio odometry, `../long_term_2026-11/rko_lio_kitti_raw.yaml`) against the real scans.

- `RESULT.md`: every phase's result, in order; each was judged by a rule written before measuring (`plans/`).
- `scripts/`: the evaluation scripts of phases 25-30 (paths are the original working directory's).

Where it ended (phases 27-31): with `--planar-depth --ground-snap 0.5` the simulated drive maps at the real scans'
error (0.92 m against 0.95 m RMSE, 2.1 km), but its odometry alone still sinks about 3x as fast as the real one
(9.0 m against 2.8 m at the end). The cause is the splat's view-dependent depth on surfaces standing on the road; a
range x elevation correction (phase 30) and a depth-variance loss at training time (phase 31) did not remove it.

KITTI raw data: CC BY-NC-SA 3.0 (Geiger et al., "Vision meets Robotics: The KITTI Dataset", IJRR 2013);
results here are for non-commercial research.
