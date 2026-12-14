# Phase 33 plan (preregistered 2026-12-10, before measuring): why a simulated scan localizes 12x worse than a real one

Segment e, phase 32's setup (d = 0, odd frames against even frames, same GICP and start offset). Three runs:
(a) simulated queries vs a map of simulated scans (even frames), (b) real queries vs a map of simulated scans,
(c) phase 32's simulated vs real map, now with the along-track error per frame and its lag-1 autocorrelation.
Classification (decided now):
- "the simulated scans are self-consistent; the splat's geometry is displaced from the real one" if (a) median <= 0.04 m
  and (c)'s along-track error has lag-1 autocorrelation >= 0.5 (a smooth displacement along the street);
- "view-dependent noise of the rendered scans" if (a) median > 0.08 m;
- otherwise mixed, reported as such.
