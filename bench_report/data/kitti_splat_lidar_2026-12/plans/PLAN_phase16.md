# Phase 16 (preregistered 2026-11-30 ~00:45Z, before training): LiDAR views with the photo steps matched
Phase 15 replaced every 4th photo step with a LiDAR step, so c_l10 had 5250 photo steps against c_w10's 7000
and lost 0.85 dB. c_l16 = phase 15's settings with --steps 9333 (7000 photo + 2333 LiDAR steps; the
densification schedule and learning-rate decay follow --steps, as in any longer run).
Same metrics; the rule of PLAN_phase15.md unchanged: out <= 5.36 %, ground <= 4.25 %, in <= 2.74 %,
PSNR >= 20.038 (splat only).
