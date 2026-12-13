# Phase 27 plan (preregistered 2026-12-07, before measuring)

Question: does the splat renderer's ray-max depth (`--planar-depth`, visloc-rs #612, RNE #610)
reduce the simulated drive's vertical drift?

Run: re-render all 7 segments (same poses_X.tum as p21/p23: revisits rendered from the first-pass
splat, `--ground`) with `--planar-depth`; build bag sim5; SLAM with the phase-23 settings
(rko_lio odometry, walking graph, loop_bbs.yaml overlay) -> p27/run_sim5r_pd_bbs.

Metric: p27_endz.py (odometry_tum.txt vs p20/run_real10 optimized; start-aligned end error).
Baseline p21/run_sim5r (= p23/run_sim5r_bbs odometry): odometry ATE 4.558 m, end z -14.1 m.

PASS iff all three: the run completes; |end z error| <= 0.75 x 14.1 = 10.6 m; odometry ATE < 4.558 m.
Also reported (no pass/fail): optimized ATE vs p23 sim5r_bbs 1.290 m and real5_bbs 0.953 m.
