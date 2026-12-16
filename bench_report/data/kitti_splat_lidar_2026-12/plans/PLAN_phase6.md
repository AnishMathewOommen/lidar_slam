# Phase 6 (preregistered 2026-11-28 19:40Z, before building the scene): a bright GrandTour window
Why: phase 4/5 window (CON-1 t+100..160 s) is dark (mean 6-50 of 255); every model makes a haze.
Window choice (made from brightness and path only, no training): CON-1 hdr_front t0+200 .. t0+260 s
(t0 = first camera stamp 1733733289.52), every sampled frame mean >= 88, path 46.5 m (dark: 43 m).
Pipeline identical to phase 4: gt_cam_bag.py, lidarslam colmap --every 2 --scale 0.4 --depth-lidar-topic,
gsplat_train 7000 steps --eval-every 1000 --max-gaussians 600000, visloc-rs with the fisheye fix (main cde1801).
Runs: b6 = photometric only; f6 = --depth-prior --depth-weight 10 --depth-every 4. In parallel.
Metric: eval_depth_fe.py median relabs on the eval views; held-out PSNR at step 7000.
Rules:
- b6 "has a geometry" iff relabs < 0.20 (the window is not degenerate like the dark one).
- f6 "holds the geometry" iff relabs < 0.20 AND PSNR >= b6 PSNR - 1 dB.
- The prior "helps" iff f6 relabs <= 0.5 x b6 relabs (KITTI: 6 % -> 2.5 %) AND PSNR >= b6 - 1 dB.
If b6 already < 0.20, report helps/not by the third rule only.
