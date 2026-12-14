# Phase 12 (preregistered 2026-11-29 ~12:00Z, before measuring): ground from the LiDAR map
Phases 8-11: the splat's road is uneven (6 cm plane residual vs the real 3 cm; ground error 5.8-8 %) and
no render- or train-side change fixed it. Hybrid: beams that end on the road take the road from the LiDAR
data instead of the splat.
Ground height field: the scans at the TRAINING images only (every image except gsplat_train's held-out
every-8th), moved to the world by the LiDAR-SLAM camera poses x KITTI calib (the held-out frames' scans
are not used); 0.25 m cells; per cell the 10th-percentile z of its points (>= 3 points); a cell's ground
height = the minimum of that over its 5x5 neighbourhood... no: the median of the 3x3 neighbourhood's
values within 0.3 m of the 3x3 minimum; empty cells filled from the nearest filled cell within 2 m.
Ray-ground intersection: march each beam from 1 m to 60 m in 0.05 m steps, first point with z <= h(x, y).
Combination per beam: splat range r_s (median depth, as phase 7) and ground range r_g:
  use r_g if r_g exists AND (no splat hit OR r_g < r_s OR the splat hit point is less than 0.3 m above h);
  else r_s.
Models c_w10 and c (segment c), metric p7/simlidar.py in / out / ground (+ road strip plane residual).
Rule (segment c, then confirm on e): the hybrid "fixes the road" iff c_w10 hybrid ground <= 4.25 % AND
in-FOV <= 2.74 % AND out-of-FOV <= 7.65 % x 1.1.
