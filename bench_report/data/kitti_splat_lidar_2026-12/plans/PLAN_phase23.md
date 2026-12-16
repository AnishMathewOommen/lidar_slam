# Phase 23 (preregistered 2026-12-01 ~02:20Z, before running): a coarse loop search for the drive's end
Phase 21/22: at the drive's end (g over a) the simulated run's odometry is ~10 m off (real5 ~3-4 m); its loop
candidates are found but small_gicp (0.5 m correspondences) cannot register them (fitness ~100, correction 0).
Change (SLAM side, the same for real and simulated): the walking backend + p23/loop_bbs.yaml (Scan Context
candidates with a 3D-BBS initial guess, values from lidarslam_mid360_rko_graph_3dbbs.yaml). Runs: real5 and sim5r
(phase 21's scans: revisits from the first-pass splat), reference real10 (phase 20, unchanged settings).
Rule: "with a coarse loop search the simulated LiDAR maps the drive" iff sim5r_bbs completes, its length is within
2 % of real5_bbs's, and ATE(sim5r_bbs) <= max(2 x ATE(real5_bbs), 1.0 m) (phase 20's rule). Also reported:
whether the end loop (g over a) closes, loop counts/fitness; and real5_bbs vs real5 (0.862 m).
