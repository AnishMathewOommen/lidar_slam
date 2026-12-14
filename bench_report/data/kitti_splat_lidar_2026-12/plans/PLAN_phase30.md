# Phase 30 plan (preregistered 2026-12-10, before measuring)

Question: does a range x elevation correction of the ray-depth (`--planar-depth`) splat returns, fitted on
segments c and f, remove the remaining pitch bias of segment e's simulated scans?

Fit: p25/simlidar25.py with PLANAR=1 (no ground field) on the held-out frames of c and f (`X_l10.ply`), dumps
p30/dump_{c,f}.npy; per (range, elevation) bin (corr.py's bins) the median (sim - real)/real of returns whose real
point is above the road (z > -1.4 m). Apply to segment e scans rendered with `--planar-depth --ground --ground-snap 0.5`:
only to the splat's returns (beams whose range differs from a ground-field-only render), each range / (1 + e).
Metric: p25/pairs.py, all points, pitch error mean per pair (baseline -0.0062 deg, sd 0.061).

Gate: |pitch error mean| <= 0.0031 deg/pair (halved) -> go on to the whole drive (separate plan); otherwise stop and
record. Also reported: per-ray accuracy of the corrected ranges on c, f is not a test (fitted there).
