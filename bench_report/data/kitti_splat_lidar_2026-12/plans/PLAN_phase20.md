# Phase 20 (preregistered 2026-11-30 ~06:40Z, before building): the whole drive on the simulated LiDAR
Segments: a 0, b 380, c 760, d 1140, e 1520, f 1900, g 2280 (first KITTI frame; 420 frames each, the
run_segment.sh pipeline: own LiDAR SLAM run, COLMAP every 2nd frame F+2..F+398). Each frame of 2..2678 with
an even index is simulated from the segment whose range centre is nearest (5 Hz), with that segment's
X_l10 splat (depth prior + --lidar-views weight 10, every 4; training frames only) and --ground from that
segment's training scans (ground_field.py). Scans are in the sensor frame, so segments join directly.
Bags (frames 2..2678): real10 (every real scan, 10 Hz), real5 (the even frames), sim5 (simulated), each
with the real IMU (deduplicated by stamp across segment bags).
SLAM: python3 -m lidarslam map with run_c's settings. Reference: real10's trajectory_optimized.tum.
Metrics: completes; length; ATE RMSE after SE(3) alignment vs the reference, for real5 and sim5.
Rule: "the simulated LiDAR maps the drive" iff sim5 completes, its length is within 2 % of real5's, and
ATE(sim5) <= max(2 x ATE(real5), 1.0 m).
Caveat: circular as phase 13 (splats and poses from LiDAR SLAM of the same scans).
