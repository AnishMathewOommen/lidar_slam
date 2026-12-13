# Phase 8 (preregistered 2026-11-29 07:35Z, before training): flat splats for the simulated LiDAR
Finding that motivates it: planar median depth (ray hit on the splat's plane) made c_w10's simulated
LiDAR worse (in-FOV 2.49 % -> 5.57 %): the trained splats are not flat (opaque ones: median
min/mid axis ratio 0.60; 2 % below 0.1), so the median depth of blobby splats gives the road streaks.
Change: train segment c as c_w10 plus the depth-normal consistency loss (2DGS/PGSR style), which
pulls splats onto surfaces: n005 = --normal-weight 0.005 --normal-start 3000; n05 = --normal-weight 0.05
--normal-start 3000. Everything else as c_w10 (7000 steps, --depth-weight 10 --depth-every 4).
Metrics (p7/simlidar.py, held-out frames, 25): in-FOV, out-of-FOV and GROUND (real returns with
z_velo < -1.3 m, i.e. road surface; Velodyne 1.73 m above it) median relative range error, for
--depth (median) and --planar-depth; flatness (opaque min/mid ratio); eval PSNR at step 7000.
Baseline c_w10: in-FOV 2.49 %, PSNR 20.338 (ground to be measured with the same script first).
Rule (segment c only, dev; a pass is then confirmed on e): a run "fixes the road" iff its best depth
mode gives GROUND error <= 0.7 x c_w10's (median depth) AND in-FOV error <= c_w10's 2.49 % x 1.1
AND PSNR >= 20.338 - 0.3.
