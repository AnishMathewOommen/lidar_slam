"""Surface displacement between two sessions (lidarslam.displacement, M3C2)."""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip('scipy')
displacement = pytest.importorskip('lidarslam.displacement')


def _scene(rng, lift=0.0):
    """A 40 m x 40 m ground plane and a wall, sampled at random; a 6 m x 6 m patch of the ground
    raised by ``lift``."""
    ground = np.c_[rng.uniform(0, 40, 160000), rng.uniform(0, 40, 160000), np.zeros(160000)]
    wall = np.c_[rng.uniform(0, 40, 40000), np.full(40000, 40.0), rng.uniform(0, 5, 40000)]
    side = np.c_[np.full(40000, 0.0), rng.uniform(0, 40, 40000), rng.uniform(0, 5, 40000)]
    points = np.r_[ground, wall, side] + rng.normal(0, 0.01, (240000, 3))
    patch = (np.abs(points[:, 0] - 20) < 3) & (np.abs(points[:, 1] - 20) < 3) & (points[:, 2] < 0.5)
    points[patch, 2] += lift
    return points


def test_a_raised_patch_is_measured_and_the_rest_is_not() -> None:
    rng = np.random.default_rng(0)
    before, after = _scene(rng), _scene(rng, lift=0.3)
    result = displacement.displacement(before, after)
    inside = (np.abs(result['cores'][:, 0] - 20) < 2) & (np.abs(result['cores'][:, 1] - 20) < 2)
    assert np.median(result['distance'][inside]) == pytest.approx(0.3, abs=0.02)
    assert result['significant'][inside].mean() > 0.9
    assert result['significant'][~inside].mean() < 0.05
    summary = displacement.summarize(result)
    assert summary['fill_m3'] == pytest.approx(0.3 * 36, rel=0.3)
    assert summary['cut_m3'] > -1.0


def test_a_shifted_session_is_realigned_per_tile() -> None:
    rng = np.random.default_rng(1)
    before, after = _scene(rng), _scene(rng) + [0.15, -0.1, 0.05]
    result = displacement.displacement(before, after)
    assert np.percentile(np.abs(result['distance']), 95) < 0.05
    assert result['significant'].mean() < 0.05
