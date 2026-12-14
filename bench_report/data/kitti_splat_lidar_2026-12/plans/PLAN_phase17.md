# Phase 17 (preregistered 2026-11-30 ~03:40Z, before running): SLAM on the best simulated LiDAR
Same as PLAN_phase13.md (segment c, 199 scans at 5 Hz, real IMU, run_c settings, reference run_c
trajectory_optimized.tum, ATE RMSE after SE(3) alignment), with the scans from c_l10.ply (--lidar-views,
phase 15) + --ground ground_c.grd instead of c_w10 + --ground.
Rule: "improves SLAM" iff ATE RMSE < 0.159 m (phase 13's c_w10 + ground) and the run completes with length
within 2 % of real5's 283.4 m. Reported against real5's 0.113 m.
