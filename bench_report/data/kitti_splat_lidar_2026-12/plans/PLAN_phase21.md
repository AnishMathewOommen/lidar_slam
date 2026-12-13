# Phase 21 (preregistered 2026-12-01 ~00:10Z, before building): one splat per place on revisits
Phase 20 (whole drive, sim5) failed: ATE 4.353 m vs real5 0.862 m; loop edges 9, median fitness 0.255 (real5 12,
0.017). Revisits in KITTI 0018 (real10 trajectory): d re-drives b's road (~24 s), g re-drives a (~12 s) and c (~6 s).
Hypothesis: on a revisit the scans come from a different segment's splat than the first pass, so loops match badly.
Change (only this): an even frame whose real10 position lies within 3 m of a real10 pose at least 80 m of travel
earlier is simulated from the segment that owns that earlier pose (its X_l10 splat and ground_X.grd); its Velodyne
pose in that splat's frame = A_X^-1 * P10(t) * E_X, where A_X is the rigid transform from run_X's trajectory to
real10's (fitted on X's frames) and E_X = run_X(t)^-1 * V_X(t) (the Velodyne in run_X's trajectory frame, from X's
COLMAP poses). Every other frame is simulated exactly as in phase 20. SLAM, bags and metrics as phase 20.
Rule: "revisit consistency is the lever" iff ATE(sim5r) <= 0.5 x 4.353 = 2.18 m AND loop-edge median fitness
<= 0.10. Reported also: phase 20's rule (ATE <= 1.724 m), loop count, odometry ATE, per-segment-aligned RMSE.
Caveat: the poses for revisit frames come from real10's loop-closed trajectory (a single world frame), as a
simulator of one map would have them; the splats themselves are unchanged.
