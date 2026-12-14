# Phase 13 (preregistered 2026-11-29 ~13:30Z, before running SLAM): LiDAR SLAM on the simulated LiDAR
Question: can lidar_slam (RKO-LIO + graph backend, the settings that built run_c) map KITTI 0018 segment c
from example 165's simulated scans instead of the real Velodyne?
Inputs, both 5 Hz (the 199 COLMAP images' frames, every 2nd KITTI frame), same /kitti/imu (all messages):
  real5: the real /kitti/velo scans at those frames;
  sim5:  example 165 scans (c_w10.ply + --ground ground_c.grd, HDL-64E-like, no noise, intensity 0) at
         the Velodyne poses of those frames (LiDAR-SLAM camera poses x KITTI calib), same stamps/frame_id.
Run: python3 -m lidarslam map BAG with rko_lio_kitti_raw.yaml + lidarslam_mid360_rko_graph_walking.yaml and
the KITTI extrinsic, exactly as run_c.
Reference: run_c/trajectory_optimized.tum (real scans, 10 Hz). Metric: ATE RMSE after SE(3) alignment over
the common stamps, and travelled length.
Rule: "the simulated LiDAR drives SLAM" iff sim5 completes, its length is within 2 % of real5's, and
ATE(sim5) <= max(2 x ATE(real5), 0.5 m).
Caveat known in advance: circular by construction (the splat and the poses come from the real LiDAR SLAM
run), so this tests whether the simulated scans are geometrically consistent enough for scan matching,
not independent ground truth.
