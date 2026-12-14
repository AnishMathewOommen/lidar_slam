# Phase 5 (preregistered 2026-11-28, before any run): fisheye depth convention fix
Change: visloc-rs trainers convert camera-z priors to distance for equidistant views
(the depth channel is |p| for a fisheye). Pinhole views unchanged (unit test), so KITTI results stand.
Scene: GrandTour CON-1 hdr_front window (gt_cam/scene), 7000 steps, same flags as Phase 4 otherwise.
Runs: f10 = --depth-weight 10 --depth-every 4 (isolates the fix vs w10);
      f100 = --depth-weight 100 --depth-every 1 (strong prior).
Baseline: base.ply (photometric only, unchanged by the fix): eval PSNR 38.67, depth relabs 0.93.
Metric: eval_depth_fe.py median relabs on the 38 eval views, eval PSNR at step 7000 from the log.
Rule: a run "holds the geometry" iff eval relabs < 0.20 AND PSNR >= 37.67 (base - 1 dB).
Fix "matters" iff f10 relabs < 0.5 x w10's 0.92. Otherwise: report no effect.
