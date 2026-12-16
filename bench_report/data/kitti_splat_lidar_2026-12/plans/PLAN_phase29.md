# Phase 29 plan (preregistered 2026-12-10, before measuring)

Question: does a higher ground snap (`--ground-snap 0.5`, example 165; phase 28 emulation halved the per-pair pitch
bias of segment e: -0.0112 -> -0.0062 deg/pair) reduce the simulated drive's vertical drift?

Run: as phase 27 (`--planar-depth --ground`, same poses, bag sim5, rko_lio odometry + walking graph + loop_bbs.yaml)
plus `--ground-snap 0.5` -> p29/run_sim5r_pds_bbs. Metric p27_endz.py.
Baseline p21/run_sim5r: odometry ATE 4.558 m, end z -14.1 m (phase 27 with planar depth: 4.792 m, -11.4 m).

PASS iff all three: the run completes; |end z error| <= 0.75 x 14.1 = 10.6 m; odometry ATE < 4.558 m.
Also reported (no pass/fail): optimized ATE vs p27 1.151 m, p23 1.290 m, real5_bbs 0.953 m.
