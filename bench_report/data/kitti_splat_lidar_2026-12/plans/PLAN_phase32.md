# Phase 32 plan (preregistered 2026-12-10, before measuring)

Question: does example 165 (`--planar-depth --ground --ground-snap 0.5`, segment e, e_l10.ply) stay usable for
LiDAR localization when the sensor leaves the recorded path?

Map: the real Velodyne scans of segment e (p25/real_e, 190 scans at 5 Hz) placed at their poses in the splat's frame
(p20/poses_e.tum), the even-index scans only, voxel 0.2 m.
Queries: the odd-index frames. Real scans (control, on path) and simulated scans rendered at the same poses moved
sideways by d = 0, 0.5, 1, 2 m (left, in the sensor's frame; d = -1 m right as well).
Localization: small_gicp GICP (0.3 m voxels, 1.0 m correspondences) of each query against the map, started from the true
pose moved by (+0.5 m, -0.3 m, yaw +1 deg); error = translation and yaw against the true (moved) pose.

Per d: success = translation error < 0.3 m and |yaw| < 1 deg. The simulator is usable at d if success >= 95 % and the
median translation error <= max(2 x the on-path simulated median, 0.05 m). Reported: the largest usable |d|.
Hypothesis (not a gate): usable up to 2 m. Caveat: a 2 m shift can put the sensor inside parked cars or hedges of this
residential street; such frames count as failures, as they would for a real sensor's simulation.
