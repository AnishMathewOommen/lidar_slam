# Phase 14 (preregistered 2026-11-29 ~20:20Z, before measuring): intensity and returns for example 165
Probe done before this plan: the splat's rendered grey does not predict the Velodyne intensity (Spearman
0.05 in view); intensity transferred from the nearest real map points (training scans, 5-NN within 0.3 m)
does (Spearman 0.32, median |diff| 0.079). So both come from LiDAR data, like the road.
Intensity model: 0.2 m voxels over the training frames' scans (world frame), per voxel the mean intensity;
a simulated return takes its voxel's value, else the mean of its 26 neighbours' known values, else the
global median. Built by a tool from LiDAR scans or a lidar_slam map with intensity.
Return model (dropouts): keep probability per (elevation bin 1 deg) x (range bin 0-5-10-20-40-80-inf m),
= min(1, real count / simulated count) fitted on the TRAINING frames of segment c (sim199 frames whose
COLMAP index % 8 != 0, real scans of the same frames); applied with a seeded RNG.
Evaluation on the 25 held-out frames (index % 8 == 0), c_w10 + --ground:
- intensity: Spearman(real, simulated) on returns whose ray the real one shares (per-ray, as phase 7) and
  median |diff|; baseline = the training frames' median intensity as a constant.
- returns: total points per scan, sim / real; per-bin count error (sum |sim - real| / real count).
Rules: intensity passes iff Spearman >= 0.25 AND median |diff| <= 0.5 x the constant baseline's.
Returns pass iff points per scan within 10 % of real AND the per-bin count error at most half of unthinned.
