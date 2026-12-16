# Phase 10 (preregistered 2026-11-29 ~10:35Z, before measuring): sub-pixel range lookup
Hypothesis: the road streaks come from the LiDAR sampler, not the splat: each beam reads the depth of the
pixel its direction falls in (nearest pixel), so on a grazing road a sub-pixel direction error becomes a
large range error (512 px faces: ~2 % at 10 m, ~4.5 % at 20 m), and beams sharing a pixel row share z.
Change (sampler only, no retraining): bilinear interpolation of INVERSE depth (1/z, exact on a plane under a
pinhole) between the 4 pixel centres around the beam's sub-pixel position; if the 4 depths differ by more
than 10 % (max/min > 1.1, an edge) or any is empty, fall back to the nearest pixel.
Models: c and c_w10 (existing), --depth (median). Metric: p7/simlidar.py groups in / out / ground.
Rule (segment c, then confirmed on e): the lookup "fixes the road" iff c_w10 ground <= 0.7 x 6.07 % = 4.25 %
AND in-FOV not worse than 2.49 % x 1.1.
