# Phase 15 (preregistered 2026-11-29 ~23:55Z, before training): LiDAR-view supervision
New trainer option (visloc-rs, uncommitted): gsplat_train --lidar-views DIR --lidar-weight W --lidar-every N:
every N-th step renders a camera at the Velodyne (no photo) and applies the depth-prior loss against the real
scan projected into it, in place of a photo step; no densification statistics on those steps.
LiDAR views (depth182/lidar_views.py): per TRAINING image of segment c (174; held-out every-8th excluded),
4 pinhole faces at the Velodyne, yaw 0/90/180/270, pitched down 11 deg, 613x185, 90 deg wide, the frame's
own scan projected (nearest point per pixel): 696 faces, 11.4 % pixel coverage. Pose check on c_w10: front
face median ratio 1.007 (77-78 % within 5 %), side/back faces 0.88-1.05 (22-33 %).
Run c_l10 = c_w10 settings (+ --depth-prior prior_c, weight 10, every 4) + --lidar-views lidar_views_c
--lidar-weight 10 --lidar-every 4, 7000 steps.
Metric: p7/simlidar.py splat only (median depth) in / out / ground on the 25 held-out frames, also with
--ground (ground_c.grd); eval PSNR at step 7000.
Rule: LiDAR views "help" iff splat-only out-of-FOV <= 0.7 x 7.65 % = 5.36 % AND ground <= 0.7 x 6.07 % =
4.25 % AND in-FOV <= 2.74 % AND PSNR >= 20.038 (c_w10 20.338 - 0.3).
