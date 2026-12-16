# Phase 11 (preregistered 2026-11-29 ~10:40Z, before building priors): denser LiDAR priors
Phases 9-10 ruled out the splats' shape and the sampler; the cause is the road surface itself: in c_w10 the
simulated road's height scatters by ~0.11 m (median |dz - median| per frame; c: 0.23 m), which a grazing
LiDAR beam turns into the streaks. The prior supervises ~10 % of each image from one scan.
Change: depth priors from the scans of the 11 nearest COLMAP images (the image's own and +-5, i.e. +-10
KITTI frames), each moved into the image's camera by the LiDAR-SLAM camera poses x KITTI calib, z-buffered
(nearest point per pixel), z in (1, 80) m. Script depth182/lidar_priors_dense.py -> depth182/prior_c_dense.
Run: c_d10 = c_w10 settings with --depth-prior prior_c_dense (weight 10, every 4).
Metric: p7/simlidar.py (median depth) on c's 25 held-out frames: in / out / ground, road height scatter
(p7 dz), eval PSNR.
Rule: denser priors "fix the road" iff c_d10 ground <= 4.25 % (0.7 x c_w10) AND in-FOV <= 2.74 % AND
PSNR >= 20.038. Caveat known in advance: moving cars smear across the accumulated scans; held-out frames'
own scans enter the priors of their neighbours (same as phase 7's caveat, a little stronger).
