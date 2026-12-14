# Phase 9 (preregistered 2026-11-29 ~09:45Z, before the full run): flatten loss
Phase 8 failed: the depth-normal loss did not thin the splats (opaque min/mid 0.60 -> 0.62-0.67) and the
road error did not drop. New trainer option gsplat_train --flat-weight W (visloc-rs, uncommitted): each
gaussian's smallest log-scale gets + W * exp(log_scale) in Adam (aux kind 3), every step.
600-step probes on segment c: min/mid 0.87 (W=0) -> 0.33 (W=1e-3, 1e-2, 1e-1 identical: Adam-normalised,
the term dominates), PSNR 14.80 -> 14.70-14.73.
Run: c_f3 = c_w10 settings + --flat-weight 1e-3, 7000 steps, segment c.
Metrics and rule exactly as PLAN_phase8.md (ground <= 4.25 %, in-FOV <= 2.74 %, PSNR >= 20.038, best of
--depth / --planar-depth), plus flatness. A pass is then confirmed on segment e.
