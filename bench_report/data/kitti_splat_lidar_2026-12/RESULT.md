# #182 result (2026-11-26, rule in PLAN.md)

Phase 1 (segment a, eval views): M2 median relabs / M1 PSNR
  baseline 0.0623 / 19.246 (retrain 0.0623 / 19.246, deterministic)
  w0.1 0.0557 / 19.300   w1 0.0399 / 19.560   w10 0.0229 / 19.539  -> selected w = 10
Phase 2 (w = 10, --depth-every 4):
  c: M2 0.0607 -> 0.0230 (-62 %), PSNR 19.992 -> 20.338 (+0.35 dB)
  e: M2 0.0609 -> 0.0267 (-56 %), PSNR 19.926 -> 19.893 (-0.03 dB)
Verdict: PASS on both (M2 >= 10 % better, PSNR drop <= 0.3 dB).
Caveats: M2 is measured against the same sensor (projected Velodyne, ~10 % pixel coverage) on held-out
views, not an independent depth GT. Training is ~1.6x slower (geometry steps on lavapipe).
Phase 3 (lateral visloc) not run.

Phase 3 (secondary, segment a; lat2 rerun with a_w10.ply in place of a.ply for queries and maps; lat2_w10/summary.txt):
  reach (lock >= 80 % at every offset 0..d, both signs): B 2.0 -> 2.5 m, A 3.5 -> 4.0 m (range cap);
  lock at +-3 m: B 60/66 -> 62/82 %, A 95/96 -> 94/98 %; at +-4 m: A 76/90 -> 80/94 %; lock 0 m 100 % for all.
  Median localization time unchanged (B 0.44 s, A 2.8 s). Queries are renders of the same splat as the map,
  so the two runs also differ in their query images; a single segment, not a claim.

Phase 4 (PLAN_phase4.md)
4.1 w10 maps with the baseline query renders (lat2_x/summary.txt): reach B 0.5 m (baseline map 2.0 m),
  A 1.5 m (3.5 m); lock at 0 m 98.8 %; median inliers at 0 m 36 vs 200. Claim "w10 map extends the reach": NO.
  Matching renders of one splat against a map rendered from another splat loses most features; so this
  measures splat-to-splat mismatch as much as map quality. Post-hoc mirror (baseline maps, w10 queries): lat2_y.
4.2 real KITTI images (real_a): lock rate, held-out odd frames (n = 199) / training even frames
  baseline B 89.9 / 84.4 %, w10 B 86.4 / 84.4 %; baseline A 79.9 / 81.9 %, w10 A 74.9 / 75.9 %;
  median error ~0.05 m everywhere. w10 vs baseline on held-out: B -3.5, A -5.0 points -> rule: "no difference"
  (both would have to be >= 5 lower for "hurts"). On real images the lateral-augmented map A is ~10 points
  worse than B for both splats.
4.1 mirror (post-hoc, lat2_y): baseline maps with the w10 query renders: reach B 1.0 m, A 1.5 m (vs w10 map +
  baseline queries B 0.5, A 1.5). Cross-splat matching costs both directions about the same (~1.5-2 m of
  reach, inliers ~200 -> ~35 at 0 m); no sign that the w10 map is better. Phase 3's gain is not a map gain.

## 4.3 segments c and e (w10 maps + w10 queries, same-splat)
| segment | B reach base -> w10 | A reach base -> w10 |
|---|---|---|
| c | 2.0 -> 2.5 m | 4.0 -> 4.0 m (cap) |
| e | 2.0 -> 2.0 m | 4.0 -> 4.0 m (cap) |
Rule "consistent with a" (B reach w10 > base on both c and e): FAILS (e unchanged).
Same-splat confound of 4.1 applies to c anyway.

## GrandTour CON-1 tutorial run (hdr_front fisheye, 60 s, 262/38 views)
base: eval PSNR 38.67, depth median relabs 0.93; w10: PSNR 38.11, relabs 0.92.
Images dark (mean 7-18/255); both collapse to a dark haze 0.3-1 m ahead of each camera.
Prior at w10 (loss / all pixels, 5.3 % coverage) does not hold geometry. 30-step smoke: 0.034.

## Phase 5 (PLAN_phase5.md): fisheye depth convention fixed (visloc-rs PR #596)

- f10 (`--depth-weight 10 --depth-every 4`): PSNR 38.404 at step 7000; eval relabs 0.8787 (within5% 0.119), train relabs 0.8559.
  - Holds the geometry: NO (0.88 ≥ 0.20). The fix matters: NO (0.88 ≥ 0.46).
- f100 run 1 was killed by a container restart at step 5000 (PSNR 36.94; log train_f100_run1.log). Retrain started 11:31Z.
- f100 (`--depth-weight 100 --depth-every 1`): never finished. Three runs died with the container, at steps 5000, 3000 and 5500 (logs train_f100_run{1,2,3}.log). The container lives 3.3-4.7 h; f100 needs ~5 h on llvmpipe (~2.4 s/step).
  - Held-out PSNR, agreeing across runs: 1000 34.22, 2000 35.21, 4000 36.58, 5000 36.94/36.95. f10 at the same steps: 34.82, 36.14, 37.58, 37.97. f10 gained +0.43 dB from 5000 to 7000; f100 at that rate would end ~37.4 < 37.67, so it would likely fail the PSNR half of the rule. No depth eval (no .ply). NOT JUDGED.
- Conclusion of phase 5: the fisheye fix is a correctness fix (visloc-rs PR #596). On this dark window it does not make the prior hold the geometry at weight 10 (92 % → 88 %).

## Phase 6 + metric correction (2026-11-28 21:30Z)

The preregistered metric (eval_depth_fe.py: render each fisheye view as a pinhole on a 2x canvas,
compare camera z) is WRONG for these models; replaced AFTER seeing phase 6 data, reasons:
- Rendering the same model and pose through the fisheye itself (render server + OPENCV_FISHEYE,
  scratchpad evfe.py) gives held-out PSNR equal to the trainer's own eval (b6 32.55 vs 32.567;
  base 38.63 vs 38.67), i.e. the training projection. The canvas gives a different depth on the
  same rays even within 5-15 deg of the axis (view 150: 4.6/5.8 m pinhole vs 9.2/15.5 m fisheye).
- Synthetic wall at 5 m (+ a near splat): both projections exact (pinhole z 5.0; fisheye
  distance 5.166 / 6.22 at 100 / 250 px = 5/cos theta). So the renderer is right on simple
  geometry; on trained models the pinhole path (EWA linearised at the 1.3x-frustum-clamped point)
  and the fisheye path (at the point) draw large near splats differently, and a model trained
  through the fisheye is only measured through the fisheye.
- LiDAR priors overlaid on images line up (pillar edges): poses, extrinsics and timing fine.
The "dark haze 0.3-1 m" reading of phases 4/5 was this artefact.

Fisheye-native metric (median over views of per-view median |d - p|/p, prior z -> distance; held-out views):

| window | model | relabs | within 5 % | PSNR (trainer, step 7000) |
|---|---|---:|---:|---:|
| dark t+100..160 | base (photometric) | 9.4 % | 34 % | 38.67 |
| dark | w10 (weight 10, before fisheye fix) | 5.3 % | 48 % | 38.11 |
| dark | f10 (weight 10, after fix) | 1.4 % | 86 % | 38.40 |
| bright t+200..260 | b6 (photometric) | 10.5 % | 35 % | 32.57 |
| bright | f6 (weight 10, after fix) | 1.2 % | 85 % | 32.54 |

Rules re-applied on the new metric (post hoc, so labelled as such):
- phase 5: f10 holds the geometry (1.4 % < 20 %, PSNR 38.40 >= 37.67); the fix matters (1.4 % < 0.5 x 5.3 %).
- phase 6: b6 has a geometry (10.5 % < 20 %); the prior helps (1.2 % <= 0.5 x 10.5 %, PSNR -0.03 dB).
KITTI (pinhole, unaffected): 6 % -> 2.5 %.

## Phase 7 (PLAN_phase7.md): the splat as a simulated LiDAR (KITTI 0018, held-out frames, 25 per segment)
Script p7/simlidar.py (4 pinhole depth faces at the Velodyne pose, each real return's own ray, range 3-60 m).
| segment | splat | in-FOV relerr | within 5 % | abs | out-of-FOV relerr | within 5 % | abs |
|---|---|---:|---:|---:|---:|---:|---:|
| c | base | 7.4 % | 39 % | 1.16 m | 13.5 % | 26 % | 1.34 m |
| c | w10 | 2.5 % | 71 % | 0.35 m | 7.7 % | 39 % | 0.74 m |
| e | base | 7.9 % | 39 % | 1.02 m | 17.8 % | 21 % | 1.55 m |
| e | w10 | 3.4 % | 60 % | 0.45 m | 10.8 % | 31 % | 0.90 m |
Hit rate ~100 % in FOV, 98-99 % outside (the splat returns something on almost every ray).
Rule: in-FOV w10 <= 0.5 x base AND <= 5 %: c 2.5 <= 3.7 yes, e 3.4 <= 3.9 yes -> CLAIM HOLDS on both.
Caveats: w10 was supervised by the same Velodyne on the training frames (every 2nd frame; held-out
frames are interleaved), so this is consistency with the sensor, not independent ground truth.
Range errors are per return medians; the abs median (0.35-0.45 m in FOV) is at median ranges ~10-15 m.
Side finding: gsplat_render_server panicked on e.ply (unaligned Vec<u8> cast) -> visloc-rs PR #602.

## Phase 8 (PLAN_phase8.md): depth-normal loss for flat splats, segment c — FAILS
Ground subset added to p7/simlidar.py (real returns z_velo < -1.3 m). Baselines: c (photometric) ground 14.6 %;
c_w10 median depth: in 2.49 %, out 7.65 %, ground 6.07 %; c_w10 planar depth: in 5.57 %, ground 11.2 %.
| run | flat (opaque min/mid) | PSNR | median depth in / out / ground | planar depth in / ground |
|---|---:|---:|---|---|
| c_w10 | 0.60 | 20.338 | 2.49 / 7.65 / 6.07 % | 5.57 / 11.2 % |
| c_n005 (normal 0.005 from 3000) | 0.62 | 20.371 | 2.64 / 8.44 / 6.58 % | 5.03 / 10.8 % |
| c_n05 (normal 0.05 from 3000) | 0.67 | 19.855 | 2.84 / 9.05 / 7.99 % | 4.61 / 11.7 % |
The depth-normal loss does not thin the splats; road error unchanged or worse. Rule fails for both.
Side finding: the "2x points" of the simulated scans is density, not geometry: only 6.6 % of simulated
points have no real return within 1 m; KITTI scans here have ~62k points (0.18 deg azimuth, ~half the beams return).

## Phase 9 (PLAN_phase9.md): flatten loss --flat-weight 1e-3, segment c — FAILS
c_f3: opaque min/mid 0.00 (99 % below 0.05: fully flat); PSNR 20.008 (< 20.038);
median depth in / out / ground 2.43 / 7.56 / 5.89 %; planar 2.85 / 7.93 / 6.60 % (hit out-of-FOV 0.90).
Flat splats do not fix the road (ground 5.89 % > 4.25 %): the road error is not the splats' shape.

## Phase 10 (PLAN_phase10.md): sub-pixel (bilinear inverse-depth) lookup — FAILS
c_w10: in / out / ground 2.44 / 7.55 / 5.96 % (nearest: 2.49 / 7.65 / 6.07 %); c: 7.27 / 13.5 / 14.5 %.
The sampler is not the cause either. Ground error sign (c_w10): median signed -2.4 % (sim road 4 cm high),
mostly scatter: road height scatter (median |dz - median| per frame) 0.110 m (c: 0.229 m), about the same
at 3-8, 8-15, 15-30 m. The splat's road is ~10 cm uneven; grazing beams turn that into the streaks.
Phase 11 (dense priors, 46.8 % pixel coverage vs ~10 %; dense vs single on shared pixels: median diff
0.18 %) started 10:38Z.

## Phase 11 (PLAN_phase11.md): dense priors (46.8 % coverage) — FAILS
c_d10: PSNR 19.577 (-0.76 dB), in / out / ground 2.68 / 8.17 / 5.81 %, road height scatter 0.110 m (unchanged).
Road strip (|y| < 4 m, |x| < 15 m) plane fit: real residual 0.032 m (87 % within 0.15 m); simulated 0.062 m
(c_w10, 67 % within 0.15 m) / 0.058 m (c_d10, 71 %). Sim - real height ahead / behind the car: +1 / -3 cm
(c_w10): no scan-skew bias. The splat's road is uneven by itself; four render- and train-side fixes
(planar depth, depth-normal loss, flatten loss, sub-pixel lookup, dense priors) leave it at 6-8 % ground error.
Likely reason: training fits the expected depth (sum T a z), the simulator reads the median depth; semi-
transparent layers on the road satisfy the first without fixing the second.

## Phase 12 (PLAN_phase12.md): ground from the LiDAR data (hybrid) — PASSES on c; e confirms (one caveat)
Ground height field from the training images' scans only (held-out frames' scans excluded), 0.25 m cells.
| segment | model | in-FOV | out-of-FOV | ground | (splat only: in / out / ground) |
|---|---|---:|---:|---:|---|
| c | c_w10 hybrid | 2.33 % | 5.43 % | 3.12 % | 2.49 / 7.65 / 6.07 % |
| c | c hybrid | 4.34 % | 9.35 % | 4.18 % | 7.36 / 13.5 / 14.6 % |
| e | e_w10 hybrid | 2.49 % | 8.52 % | 3.81 % | 3.41 / 10.84 / 9.65 % |
| e | e hybrid | 4.19 % | 12.6 % | 5.08 % | 7.89 / 17.8 / - % |
Rule on c: ground 3.12 <= 4.25, in 2.33 <= 2.74, out 5.43 <= 8.42 -> PASS.
On e: ground 3.81 <= 4.25 and in 2.49 <= 2.74 pass; out 8.52 vs the c-derived absolute 8.42: misses by 0.1
point; relative to e's own splat-only 10.84 % it improves by 21 % (the rule's intent: not worse x 1.1).
Phase 12 implemented in RNE example 165 --ground (RobotNativeEngine PR #603); ground_field.py's .grd gives
the same numbers (c_w10 2.32 / 5.44 / 3.12 %, e_w10 2.49 / 8.53 / 3.81 %); end-to-end NN 0.164 -> 0.130 m (c).

## Phase 13 (PLAN_phase13.md): lidar_slam on the simulated LiDAR — PASSES
Segment c, 5 Hz (199 scans), same IMU and settings as run_c; reference run_c/trajectory_optimized.tum (real, 10 Hz).
| input | completes | length | ATE RMSE (optimized) | median | max | odometry ATE RMSE |
|---|---|---:|---:|---:|---:|---:|
| real5 (real Velodyne at 5 Hz) | yes | 283.4 m | 0.113 m | 0.067 | 1.042 | 0.203 m |
| sim5 (example 165, c_w10 + --ground) | yes | 285.1 m | 0.159 m | 0.141 | 0.302 | 0.189 m |
| sim5nog (example 165, c_w10, splat only) | yes | 285.2 m | 0.240 m | 0.192 | 0.486 | 0.263 m |
Rule: completes, length within 2 % of real5 (0.6 %), ATE 0.159 <= max(2 x 0.113, 0.5) -> PASS.
The ground from LiDAR data also helps SLAM (0.240 -> 0.159 m). Circular by construction (splat and poses
come from the real LiDAR SLAM run); tests scan-matching consistency, not independent ground truth.

## Phase 14 (PLAN_phase14.md): intensity and returns — both FAIL their rules
Splat grey vs real intensity: Spearman 0.05 (no signal). Intensity from 0.2 m voxels of the training scans:
held-out Spearman 0.32 (>= 0.25 ok) but median |diff| 0.077 vs a constant 0.31's 0.080 (needs <= 0.040): FAIL.
Returns: keep probability per (1 deg elevation x range) fitted on training frames: held-out per-bin count
error 1.53 -> 0.27 (halved: ok) but points per scan sim/real 2.08 -> 0.83 (needs 0.9-1.1): FAIL; thinning
cannot add returns in bins where the simulation has fewer points than the real scan.
Neither goes into example 165.

## Phase 15 (PLAN_phase15.md): LiDAR-view supervision, 7000 steps — FAILS the rule, best geometry so far
c_l10 (--lidar-views, weight 10, every 4th step, 696 faces from the training frames' scans): PSNR 19.490.
| | in-FOV | out-of-FOV | ground | PSNR |
|---|---:|---:|---:|---:|
| c_w10 splat only | 2.49 % | 7.65 % | 6.07 % | 20.338 |
| c_l10 splat only | 2.23 % | 5.72 % | 5.52 % | 19.490 |
| c_w10 + --ground | 2.32 % | 5.44 % | 3.12 % | |
| c_l10 + --ground | 2.21 % | 3.72 % | 2.87 % | |
Rule: out 5.72 > 5.36, ground 5.52 > 4.25, PSNR 19.49 < 20.04 -> FAIL (in-FOV passes).
Confound: a quarter of the 7000 steps were LiDAR steps (5250 photo steps vs 7000 for c_w10).

## Phase 16 (PLAN_phase16.md): LiDAR views with 7000 photo steps (9333 total) — FAILS; the confound is not it
Held-out PSNR (p7/psnr_eval.py, matches the trainer's eval: c_w10 20.338, c_l10 19.491): c_l16 19.033.
c_l16 splat only: in / out / ground 2.42 / 5.97 / 6.28 %; with --ground 2.17 / 4.03 / 2.89 %.
More photo steps did not bring PSNR back (it fell further): the LiDAR-view steps themselves cost image
quality (~0.85-1.3 dB) while improving the LiDAR-view geometry (out-of-FOV 7.65 -> 5.7-6.0 %).
Trade-off, not a free gain: a LiDAR simulator could use a LiDAR-trained splat, a camera simulator the
photometric/depth-prior one.

## Phase 17 (PLAN_phase17.md): SLAM on c_l10 + --ground — PASSES by the letter (0.155 < 0.159 m), no real change
sim5l: completes, 284.1 m (real5 283.4 m: 0.25 %), ATE RMSE 0.155 m (median 0.127, max 0.942); odometry 0.223 m.
The 4 mm gain over c_w10 + ground is within run-to-run noise; the scan-matching result is unchanged.

## Phase 18 result (2026-11-30 ~11:40Z): --lidar-views on segment e — HOLDS
e_l10 (PLAN_phase18.md), held-out 25 frames, median relative error in / out / ground:
- splat only: e_w10 3.41 / 10.84 / 9.65 %  ->  e_l10 2.85 / 8.49 / 6.72 %  (rule: out <= 9.21 % AND in <= 3.75 %: PASS)
- + ground_e.grd: e_w10 2.49 / 8.52 / 3.81 %  ->  e_l10 2.59 / 5.12 / 3.18 %
- held-out PSNR: e_w10 19.894 -> e_l10 19.520 (-0.37 dB; c was -0.85 dB)
Out-of-FOV gain on e 0.78x (c 0.75x). Files p7/p18_e_l10.txt, p18g_e_l10.txt, p18psnr_*.txt.

## Phase 19 result (2026-11-30 ~13:10Z): the --lidar-weight trade-off — FAILS ("one splat for both": no)
Segment c, held-out 25 frames, splat only, median relative error in / out / ground, and held-out PSNR:
- weight 0 (c_w10):  2.49 / 7.65 / 6.07 %, PSNR 20.338
- weight 1 (c_l1):   2.60 / 6.48 / 5.88 %, PSNR 19.728
- weight 3 (c_l3):   2.17 / 5.90 / 5.51 %, PSNR 19.801
- weight 10 (c_l10): 2.23 / 5.72 / 5.52 %, PSNR 19.491
Rule needs PSNR >= 20.038 AND out <= 6.50 %: no weight reaches the PSNR bar. The PSNR drop is ~0.5-0.85 dB already
at weight 1, so it is not set by the weight; likely by the LiDAR-view steps themselves (every 4th step is not a
photo step, i.e. 25 % fewer photometric steps) — untested. Best LiDAR-side weight here: 3 (about as good as 10 and
0.3 dB better PSNR). Files p7/p19_c_l{1,3}.txt, p7/p19psnr_c_l{1,3}.txt.

## Phase 20 result (2026-11-30 22:20Z): the whole drive (2.1 km) on the simulated LiDAR — FAILS
KITTI 2011_09_30_drive_0018, frames 2..2678; 7 segment splats (X_l10) + ground_X.grd; driver p20/p20.sh
(poses.py, bags.py, ate.py). Reference: real10's trajectory_optimized.tum (real Velodyne, 10 Hz, 2677 scans).
| input | completes | length | ATE RMSE (optimized) | median | max | odometry ATE RMSE |
|---|---|---:|---:|---:|---:|---:|
| real5 (real, 5 Hz, 1339 scans) | yes | 2119.4 m | 0.862 m | 0.667 | 2.317 | 2.319 m |
| sim5 (example 165, 1339 scans) | yes | 2124.2 m | 4.353 m | 2.354 | 12.079 | 4.500 m |
Rule: completes (yes), length within 2 % (+0.23 %, yes), ATE 4.353 <= max(2 x 0.862, 1.0) = 1.724: NO -> FAIL.
Breakdown (p20, same alignment): locally the simulated scans still map as well as in phase 13 —
per-segment-aligned RMSE sim5 0.14-0.36 m (real5 0.08-0.17), 100 m length error median 0.099 / p95 0.260 m
(real5 0.073 / 0.130). Globally it drifts: odometry ATE 2x real5's (4.50 vs 2.32 m), the error grows toward
the end (segment g 9.98 m vs real5 1.18 m), and the loop closures are fewer and much worse fitting (9 edges,
median fitness 0.255 vs real5 12 edges 0.017): revisits are rendered from a different segment's splat, so
they do not match the earlier simulated scans as tightly as real scans match each other.
Reading: the simulated LiDAR is good for local scan matching (one splat), not yet for 2 km drift/loop
closure across separately trained splats. Next lever (untested): one splat over the revisited stretches,
or the segment splats registered into one frame before simulation.
Disk notes: bag_sim5 first failed on a full disk (scans + bag); bags.py now drops each segment's scans once
written. Deleted (regenerable): p7/sim199*, p7/dump_*.npy, lidar_views_{a..g}, bags after their SLAM runs.

## Phase 21 result (2026-12-01 01:00Z): one splat per place on revisits — FAILS (half: the loops are fixed)
217 revisit frames (d over b's road, g over a's and c's) simulated from the first-pass segment's splat
(p21/poses21.py: Velodyne pose via real10, matches COLMAP on own frames to a median 0.02-0.10 m); all else as phase 20.
| run | ATE RMSE | odometry ATE | loop edges | loop fitness median |
|---|---:|---:|---:|---:|
| real5 | 0.862 m | 2.319 m | 12 | 0.017 |
| sim5 (phase 20) | 4.353 m | 4.500 m | 9 | 0.255 |
| sim5r (phase 21) | 4.377 m | 4.558 m | 7 | 0.019 |
Rule: ATE <= 2.18 m: NO (4.377); fitness <= 0.10: yes -> FAIL. Phase 20's rule (1.724 m): no.
What it shows: with one splat per place the loop closures fit as tightly as the real scans' (0.019 vs 0.017),
so the bad loops in phase 20 were the cross-splat mismatch. But all 7 sim5r loops are the d-over-b ones; real5
also closes the end of the drive (edges 43-954 g over a, 588-991 and 306-999), sim5r finds no candidate there.
By segment g the simulated odometry has drifted 9.4 m (real5 3.0 m), mostly from segment f on (odometry error per
segment f 4.3 vs 2.0 m, f locally 0.18 vs 0.07 m), beyond the loop search's reach, so the 10 m error at the end is
never corrected. The remaining lever is the simulated scans' odometry drift (segments f, g), not the loops.

## Phase 22 (exploratory, no decision rule): why the simulated odometry drifts in segments f, g
- Scan fidelity per segment (X_l10 + ground_X.grd, held-out 25 frames, median rel. error in / out / ground):
  a 2.11/4.76/2.74, b 2.22/4.37/3.14, c 2.2/3.7/2.9, d 2.43/4.55/2.88, e 2.59/5.12/3.18, f 1.84/3.37/2.29,
  g 1.77/3.25/2.19 % (p7/p22g_*). f and g have the BEST simulated scans: the drift there is not scan quality.
- Odometry drift over 10 s windows vs real10 (p22drift.py), yaw deg / distance scale:
  real5 all segments yaw 0.11-0.23 (g 0.72), scale -0.04..-0.13 % (g -0.85 %);
  sim5r yaw 0.12-0.29 (g 1.14), scale +0.08..+0.29 % (g -0.49 %). The simulated odometry over-measures distance
  in every segment by ~0.2 % against the real one (~4-5 m over 2.1 km); g is hard for both (yaw).
- Not the cause: sweep motion (KITTI scans carry no per-point time, rko_lio deskew is off): distorting simulated
  scans by the real10 motion during a 0.1 s sweep, either spin direction, did not bring them closer to the real
  scans (p22sign.py, segment f, median NN 0.10-0.16 m unchanged or worse). Range scale: signed median range error
  f +0.2 % all / -0.5 % above ground, c +0.6 % / -0.3 % — mixed sign, no clean scale bias.
Reading: the 10 m end error is a small, systematic distance over-estimate in every segment, accumulated over 2 km,
which keeps the drive's end out of the loop search radius (phase 21). Cause still open.

## Phase 23 (coarse loop search: Scan Context + 3D-BBS, same overlay for real and simulated) — PASS
Rule (PLAN_phase23.md): sim5r_bbs completes, length within 2 % of real5_bbs, ATE <= max(2 x ATE(real5_bbs), 1.0 m).
| run | length | ATE RMSE (opt) | max | loops | fitness med |
|---|---|---|---|---|---|
| real5 (p20, fine search only) | 2119.4 m | 0.862 m | 2.317 m | 12 | 0.017 |
| sim5r (p21, fine search only) | 2124.9 m | 4.377 m | 11.169 m | 7 | 0.019 |
| real5_bbs | 2119.5 m | 0.953 m | 2.243 m | 15 | 0.033 |
| sim5r_bbs | 2125.0 m | 1.290 m | 2.665 m | 11 | 0.045 |
Limit max(2 x 0.953, 1.0) = 1.906 m; 1.290 m passes; length +0.26 %. Odometry-only ATE is unchanged (sim 4.558, real 2.319 m).
End loop (g over a) now closes in the simulated run: edges (4,917), (38,950), (48,960) (before: none); real5_bbs
also closes it ((25,934), (34,943), (46,954)). Real run with the coarse search: 0.953 m vs 0.862 m (slightly worse, max lower).
Note: the run hit a full disk at 08:00 while building bag_sim5; partial bag, old map outputs and refine171/skbuild deleted, restarted (simulations reused).

## Phase 24 (diagnosis, no preregistered rule): the simulated drift is vertical, not scale
Scripts p24scale.py, p24odom.py (+ inline checks). 10 s window distance ratios, median per segment:
- real5 odometry vs real10: -0.06..-0.09 %; sim5 odometry vs real10: +0.04..+0.15 %;
- sim5 odometry vs the splat poses it was rendered at: -0.01..+0.14 %; splat poses vs real10: -0.03..+0.16 % (f).
Odometry-only ATE with a Sim(3) fit: sim5 4.500 m (scale 1.0003) = SE(3) 4.500 m; real5 2.281 m. Scale explains nothing.
Error at the drive's end after a start alignment: sim5 14.5 m, of which z -13.1 m (real5 3.8 m, z -0.9 m); z error at
segment starts a..g, end: sim 0/0.2/0/-0.9/-2.0/4.4/-7.3/-13.1, real 0/-0.7/0.4/-2.2/-0.8/2.7/-4.3/-0.9.
Phase 22's "+0.1..+0.3 % scale" reading was wrong; the docs (#606) sentence was corrected on the branch (a0d7f4c + fix).
Next lever: why the simulated odometry loses height (ground field per segment, pitch at splat boundaries, segment g).

## Phase 25 (diagnosis): where the simulated pitch drift comes from (segment e)
p25win.py / p25pitch.py: per 10 s window the simulated odometry's relative pitch error sums to -0.45..-1.74 deg per
segment in a-e and g (real5: -0.47..+0.09); dz per window is small, so the 13 m vertical error is pitch drift.
Splat poses (COLMAP, Velodyne frame) vs real10 in the base frame (x inv(extrinsic)): rotation over each segment
0.2-0.9 deg, pitch within +-0.2 deg -> the render poses are not the cause (p25pitch's raw splat-vs-real10 numbers mixed
the Velodyne and base frames; ignore them).
p25/pairs.py: GICP between consecutive scans of segment e (190 scans, 5 Hz), initial guess = truth, error vs truth:
| scans | pitch err mean/pair | sum over e | sd |
|---|---|---|---|
| real (truth = real10, itself noisy) | +0.003 deg | +0.59 | 0.140 |
| sim, --ground (as in p20) | -0.0147 deg | -2.77 | 0.074 |
| sim, no ground | -0.0199 deg | -3.75 | 0.116 |
| sim, --ground, face 1024 px | -0.0113 deg | -2.13 | 0.065 |
| sim, above-ground points only | -0.0258 deg | -4.88 | 0.137 |
| real, above-ground points only | -0.0056 deg | -1.07 | 0.115 |
p25/resid.py: with the truth alignment, scan k+1's ground behind the car lies +6..+10 mm above scan k's at 10-40 m,
in front -1..+6 mm: surfaces appear higher the farther they are, which registration absorbs as pitch.
Reading: the bias is in the simulated scans themselves, mostly from the splat's geometry above the road (view-dependent
rendered depth); the ground field reduces it, the face resolution explains about a quarter.

### Phase 25b: what the simulated scans' pitch bias is made of (segment e, p25/corr.py, pairs.py)
Real vs simulated range along the same ray (segments c, f held-out frames, above-road points): the splat's median
depth is range-compressed - near surfaces too far (+0.35..+0.92 % at 3-10 m), far ones too near (-0.5..-1.0 % at
45-60 m), steep downward beams +2.5..+4.6 %. Correcting each above-road simulated range by that (range x elevation)
table (fitted on c and f, applied to e):
| scans of e | pitch err mean/pair (all points) | above-road only | ground only |
|---|---|---|---|
| sim (p20 settings) | -0.0147 | -0.0258 | -0.0063 |
| sim, range-bias corrected | -0.0114 | -0.0127 | - |
| sim, 1024 px faces | -0.0113 | - | - |
| sim, 1024 px + corrected | -0.0095 | -0.0181 | -0.0055 |
| real (truth real10, noisy) | +0.0031 | -0.0056 | +0.0064 |
Reading: no single cause. The depth's range compression is about half of the above-road part; pixel quantization a
quarter of the total; the ground field leaves its own -0.006/pair. Together they remove about a third of the bias.

## Phase 26: ray-intersection depth in the renderer (visloc-rs, uncommitted branch claude/jolly-gauss-dliz8l)
gsplat_render_server --planar-depth: the median splat's depth is the camera z of its densest point on the pixel's
ray, z = (r^T S mu)/(r^T S r), S = Sigma^-1 (exact, per pixel; coefficients from project_visible). Default unchanged
(plain output byte-identical to before). A first linearised version (conditional-mean slope) was far off and dropped.
Target set before measuring: halve the simulated pitch bias of segment e (-0.0147 -> <= -0.0075 deg/pair). NOT MET:
| e, --ground | pitch err/pair all | above-road | ground |
|---|---|---|---|
| centre depth (p20) | -0.0147 | -0.0258 | -0.0063 |
| ray depth | -0.0112 | -0.0066 | - |
| ray depth + interpolated ground march (RNE change, reverted) | -0.0106 | -0.0068 | -0.0058 |
| real (noisy truth) | +0.0031 | -0.0056 | +0.0064 |
Per-ray accuracy on f (25 held-out frames, median rel err in/out/ground): centre 1.84/3.37/2.29 %, ray 1.87/3.29/2.07 %.
Range compression is not from the centre depth: with ray depth near surfaces come back even farther (+1.43 % at 3-10 m
vs +0.71 %), far the same (-0.57 %). A transmittance threshold of 0.7 instead of 0.5 is much worse (out 11.4 %).
Reading: ray depth removes the above-road part of the pitch bias (to the real scans' level); what is left comes with
the ground returns (z <= -1.4 m in the sensor frame), not from the ground march.

## Phase 27 (PLAN_phase27.md): whole drive with `--planar-depth` — FAIL

| run | odometry ATE | end error | end z | optimized ATE | loops |
|---|---|---|---|---|---|
| p21/run_sim5r (baseline) | 4.558 m | 14.5 m | -14.1 m | (p23 bbs) 1.290 m | 11 |
| p27/run_sim5r_pd_bbs | 4.792 m | 12.0 m | -11.4 m | 1.151 m | 13 |
| p23/run_real5_bbs (real) | 2.319 m | 4.9 m | -2.8 m | 0.953 m | 15 |

Rule: |end z| <= 10.6 m (got 11.4: miss) and odometry ATE < 4.558 m (got 4.792: miss) -> FAIL.
Ray depth trims the vertical drift by ~19 %, not the 25 % required; odometry ATE slightly worse.
Not judged: optimized ATE improved 1.290 -> 1.151 m (2 more loops). The remaining ground-related
pitch bias (phase 26) dominates.

## Phase 28 (diagnosis): where the remaining pitch bias of ray-depth scans sits (segment e, p28/)
Ray-depth scans of e (`--planar-depth --ground`, p28/ray_e) split per beam by comparing each return with a
ground-field-only render of the same pose (p28/gonly_e: one invisible Gaussian as the splat; split.py, snap.py,
nogsub.py; pitch error/pair by p25/pairs.py, truth init; sd/sqrt(189) gives the standard error):
| scans of e | pitch err/pair | sd |
|---|---|---|
| ray depth, as simulated | -0.0112 | 0.086 |
| ground field only (no splat) | +0.0015 | 0.014 |
| only the ground-field hits of ray_e | -0.0014 | 0.023 |
| ground snap 0.3 -> 0.5 m (emulated; 0.3 reproduces ray_e exactly) | -0.0062 | 0.061 |
| ground snap 0.7 / 1.0 m | -0.0077 / -0.0077 | 0.045 / 0.041 |
| ground hits + splat returns >= 0.5 / 1 / 2 / 4 m above the ground | -0.0051 / -0.0043 / -0.0065 / -0.0042 | 0.06 / 0.09 / 0.03 / 0.03 |
| without splat returns of beams that have no ground hit (24k/scan) | +0.0005 | 0.072 |
| ... only those with sensor z <= 0 (18k) / z > 0 (5k) | -0.0077 / -0.0135 | |
| ... only those within 40 m (23k) / beyond (0.9k) | -0.0043 / -0.0105 | |
Reading: the ground field itself is clean (phase 26's "ground" subset z <= -1.4 m mixes in low splat returns). The bias
comes with the splat's geometry standing on or beyond the road (cars, walls, vegetation), spread over near range and
below-sensor height, not one class; snapping more of it to the ground removes up to half. Consistent with the
view-dependent range error of the rendered depth (phase 25b/26: near surfaces too far, far ones too near).

## Phase 29 (PLAN_phase29.md): whole drive with `--planar-depth --ground-snap 0.5` — PASS
| run | odometry ATE | end error | end z | optimized ATE | loops |
|---|---|---|---|---|---|
| p21/run_sim5r (baseline) | 4.558 m | 14.5 m | -14.1 m | (p23 bbs) 1.290 m | 11 |
| p27/run_sim5r_pd_bbs (ray depth) | 4.792 m | 12.0 m | -11.4 m | 1.151 m | 13 |
| p29/run_sim5r_pds_bbs (ray depth + snap 0.5) | 4.154 m | 9.8 m | -9.0 m | 0.920 m | 12 |
| p23/run_real5_bbs (real) | 2.319 m | 4.9 m | -2.8 m | 0.953 m | 15 |
Rule: |end z| 9.0 <= 10.6 m and odometry ATE 4.154 < 4.558 m -> PASS. Optimized ATE 0.920 m, at the real scans' level
(0.953 m). The odometry still drifts about 3x the real one in height; the rest is the splat's view-dependent depth on
standing objects (phase 28).

## Phase 30 (PLAN_phase30.md): range x elevation correction of ray depth — gate NOT met, stopped
Table fitted on held-out frames of c and f (PLANAR=1, splat only, above-road returns; p30/tab.npy, % = median
(sim-real)/real): 3-6 m +0.9..+3.6 %, 6-15 m +0.4..+2.1 %, 15-20 m +0.3..+0.5 %, 20-30 m about 0, 30-45 m -0.2..-1.2 %,
45-60 m -0.9..-3.9 %. Applied to segment e's splat returns (`--planar-depth --ground-snap 0.5`):
pitch err/pair -0.0062 -> -0.0067 deg (sd 0.061 -> 0.071). Gate (|bias| <= 0.0031) not met.
Reading: the range compression is real but, as a function of range and elevation, does not carry the pitch bias; what is
left is per-surface and view-dependent (which splat a pixel's ray meets first changes with the viewpoint), not a range law.

## Phase 31 (PLAN_phase31.md): depth-variance loss on the LiDAR views at training time — FAIL
e_v10 = e_l10's recipe + `--lidar-var-weight 10` (visloc-rs f6ac0af, branch only). 7000 steps, 3623 s.
| segment e | pitch err/pair (`--planar-depth --ground-snap 0.5`) | in / out / ground (+ ground, held-out) | held-out PSNR |
|---|---|---|---|
| e_l10 | -0.0062 (sd 0.061) | 2.59 / 5.12 / 3.18 % | 19.520 |
| e_v10 | -0.0100 (sd 0.043) | 2.33 / 8.35 / 3.19 % | 19.179 |
Gate: |bias| 0.0100 > 0.0031, out-of-FOV 8.35 % > 5.63 % -> FAIL on both. In-FOV improved (2.59 -> 2.33 %).
Reading: concentrating each ray's depth on one surface makes the rendered depth sharper in the camera's view but
behind/beside the car (seen only by the LiDAR views) it picks the wrong surface more often, and the pitch bias grows.
Not pursued further (no weight sweep).

## Phase 32 (PLAN_phase32.md): localization off the recorded path (segment e) — usable only on path by the letter
GICP of the odd frames against a map of the even real scans (0.2 m voxels), started 0.58 m / 1 deg off the truth:
| queries | success (< 0.3 m, < 1 deg) | trans err median / p90 / max | yaw median |
|---|---|---|---|
| real scans, on path | 100.0 % | 0.011 / 0.020 / 0.03 m | 0.011 deg |
| simulated, d = 0 | 95.8 % | 0.133 / 0.220 / 0.48 m | 0.085 deg |
| simulated, d = +0.5 m | 92.6 % | 0.139 / 0.237 / 0.63 m | 0.083 deg |
| simulated, d = +1 m | 93.7 % | 0.136 / 0.242 / 0.37 m | 0.093 deg |
| simulated, d = +2 m | 93.7 % | 0.160 / 0.251 / 0.56 m | 0.117 deg |
| simulated, d = -1 m | 96.8 % | 0.133 / 0.216 / 0.52 m | 0.066 deg |
Rule (success >= 95 % and median <= 0.266 m): d = 0 and -1 m pass, +0.5, +1, +2 m miss on success (92.6-93.7 %).
Largest usable |d| by the letter: 1 m to the right only; to the left, none.
Reading: leaving the path costs little (median 0.13 -> 0.16 m at 2 m, success within 3 points); what limits it is the
on-path fidelity itself: a simulated scan localizes 12x worse than a real one, zero-mean (mean error -0.03 / +0.03 /
+0.02 m), spread mostly along the street (sd 0.13 m forward, 0.10 m sideways, 0.007 m up). The real control is
optimistic (its map is the same sensor's scans of the same place).

## Phase 33 (PLAN_phase33.md): why a simulated scan localizes 12x worse — the splat's geometry is displaced
| map / queries (segment e, d = 0) | success | trans err median / p90 | along-track error: lag-1 autocorr, sd |
|---|---|---|---|
| (a) simulated / simulated | 98.9 % | 0.018 / 0.084 m | 0.03, 0.049 m |
| (b) simulated / real | 90.5 % | 0.173 / 0.294 m | 0.55, 0.112 m |
| (c) real / simulated (phase 32) | 95.8 % | 0.133 / 0.220 m | 0.51, 0.128 m |
Classification: (a) <= 0.04 m and (c) autocorr >= 0.5 -> the simulated scans are self-consistent; the splat's geometry
is displaced from the real one, smoothly along the street. Not the poses: the splat-frame Velodyne poses agree with the
real-scan SLAM trajectory to 0.013-0.018 m (sd, forward) over 1-10 frames. The displacement matches the splat's range
error (held-out median 2.6 % in view, 5.1 % outside: 0.1-0.3 m at 5-10 m).
Implication: a simulator test that localizes simulated scans against a map built from the same simulator sees 0.02 m;
against the real world's map, 0.13 m. Off-path (phase 32) adds little on top.
