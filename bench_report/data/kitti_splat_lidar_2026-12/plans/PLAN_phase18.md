# Phase 18 (preregistered 2026-11-30 ~06:25Z, before building or training): --lidar-views on segment e
Confirms phase 15 on another stretch. e_l10 = e_w10's settings (colmap_e, prior_e, weight 10 every 4,
7000 steps) + --lidar-views lidar_views_e (lidar_views.py on drive_e/colmap_e: training frames only)
--lidar-weight 10 --lidar-every 4.
Baseline e_w10 (phase 7/12): splat only in / out / ground 3.41 / 10.84 / 9.65 %; + ground_e.grd 2.49 / 8.52 /
3.81 %; PSNR from p7/psnr_eval.py.
Rule (the effect seen on c, relative): --lidar-views "holds on e" iff splat-only out-of-FOV <= 0.85 x 10.84 %
= 9.21 % AND in-FOV <= 3.41 % x 1.1 = 3.75 % (c: 7.65 -> 5.72, i.e. 0.75x). The PSNR cost is reported.
