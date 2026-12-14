# Phase 31 plan (preregistered 2026-12-10, before measuring)

Question: does a depth-variance loss on the LiDAR views at training time (visloc-rs gsplat_train
`--lidar-var-weight`, new: per pixel with a scan prior, (E[z^2] - E[z]^2) / P^2 over the blending weights) make
the splat's rendered depth view-consistent enough to cut the simulated scans' pitch bias?

Train: segment e exactly as e_l10 (colmap_e, 7000 steps, depth priors weight 10 every 4, LiDAR views weight 10 every
4, max 600000 gaussians) plus `--lidar-var-weight 10` -> e_v10.ply (one value, no tuning).
Simulate segment e (p20/poses_e.tum, `--ground ground_e.grd --planar-depth --ground-snap 0.5`); metric p25/pairs.py all
points, pitch error mean per pair. Baseline e_l10, same settings: -0.0062 deg (sd 0.061).

Gate (both): |pitch error mean| <= 0.0031 deg/pair, and the held-out range accuracy with the ground field does not get
worse by more than 10 % relative in any of in / out / ground (e_l10 + ground: 2.59 / 5.12 / 3.18 %, simlidar25.py,
GROUND=ground_e.grd, centre depth as in phase 18). Pass -> train all seven segments and rerun the whole drive
(separate plan). Also reported: held-out PSNR (trainer's eval).
