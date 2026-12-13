# #182 Phase 4 — follow-ups to Phase 3 (preregistered 2026-11-26, before any of these runs)

Splats: baseline a/c/e.ply (kitti/), depth-supervised a/c/e_w10.ply (depth182/, w = 10, every 4th step).
Maps, localizer, lock (< 0.5 m and < 2 deg), reach (contiguous from 0, lock >= 80 % at +-d) as lat2/PLAN.md.

## 4.1 Map effect alone (segment a)
Maps B and A built from a_w10 (lat2_w10/map_B, map_A), localized with the *baseline* query renders
(lat2/q_rgb, rendered from a.ply), compared with lat2's baseline maps on the same queries.
Claim "the depth-supervised map extends the reach" iff reach(B, w10 map) > reach(B, baseline map) = 2.0 m.
A is reported (baseline A reach 3.5 m).

## 4.2 Real camera images (segment a)
Queries: the real KITTI image_02 frames held out from 3DGS training (odd frames 1..397, 199 images;
training used even frames 2..398), shifted by (+11.11, +1.89) px so the principal point matches the
renders' (613, 185); ground truth = cams_a.tum (lidar_slam poses). Even frames reported separately.
Maps: B and A of the baseline (lat2) and of w10 (lat2_w10). Per map: lock rate and median error.
Reading: w10 "helps on real images" if its lock rate is >= 5 points higher than baseline for both B and A;
"hurts" if >= 5 points lower for both; otherwise no difference.

## 4.3 Segments c and e
lat2 pipeline (run_segment.sh steps) with c_w10 / e_w10 in place of c / e (queries and maps rendered from
the w10 splat, as Phase 3). Compared with lat2_c / lat2_e (baseline B reach 2.0 m, A >= 4 m cap).
"Consistent with segment a" iff reach(B) w10 > baseline on both c and e. A is capped at 4 m: reported.

None of these changes a default or a public claim; results are reported as measured.
