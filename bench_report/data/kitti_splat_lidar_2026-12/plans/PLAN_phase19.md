# Phase 19 (preregistered 2026-11-30 ~06:40Z, before training): the --lidar-weight trade-off
Segment c, phase 15's settings with --lidar-weight 1 (c_l1) and 3 (c_l3); c_w10 (0) and c_l10 (10) known:
PSNR 20.338 / 19.491, splat-only out-of-FOV 7.65 / 5.72 %, in 2.49 / 2.23 %, ground 6.07 / 5.52 %.
Metrics as phase 15 (p7/simlidar.py splat only; p7/psnr_eval.py).
Rule: "one splat for both" iff a weight gives PSNR >= 20.038 (c_w10 - 0.3 dB) AND out-of-FOV <= 6.50 %
(at least 60 % of c_l10's gain, 7.65 - 0.6 x 1.93). The best weight is the lowest out-of-FOV among runs
with PSNR >= 20.038.
