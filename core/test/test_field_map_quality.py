"""Regression checks for measured-return export and held-out merge alignment."""

from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation, Slerp

pytest.importorskip('lidarslam._core')
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))

from export_field_map import isolated_points, representatives, sweep_to_map  # noqa: E402
from merge_gnss_field_maps import overlap_height  # noqa: E402


def test_voxel_selection_keeps_measured_intensity():
    candidates = np.array([[.01, .05, .05, 20.], [.05, .05, .05, 80.],
                           [.15, .05, .05, 140.]], dtype=np.float32)
    result = representatives(candidates, .10)
    np.testing.assert_array_equal(result, candidates[1:])


def test_filter_removes_isolated_returns():
    points = np.array([[0., 0., 0., 10.], [.03, 0., 0., 20.],
                       [0., .03, 0., 30.], [10., 10., 10., 40.]], dtype=np.float32)
    np.testing.assert_array_equal(isolated_points(points, .6, 2), points[:3])


def test_sweep_motion_relative_to_optimized_pose():
    odom = np.array([[0., 0., 0., 0., 0., 0., 0., 1.],
                     [.1, .2, 0., 0., 0., 0., 0., 1.]])
    rotations = Slerp(odom[:, 0], Rotation.from_quat(odom[:, 4:]))
    key_rotation = Rotation.from_euler('z', 90, degrees=True)
    keyframe = np.r_[.1, 1., 2., 0., key_rotation.as_quat()]
    mount = Rotation.identity(), np.array([.5, 0., 0.])
    points = sweep_to_map(np.array([[1., 0., 0.], [1., 0., 0.]]),
                          np.array([0., .1]), np.array([11., 22.]), 0.,
                          keyframe, odom, rotations, mount)
    np.testing.assert_allclose(points, [[1., 3.3, 0., 11.], [1., 3.5, 0., 22.]], atol=1e-6)


def test_height_alignment_requires_held_out_improvement():
    x, y = np.indices((40, 40), dtype=np.int64).reshape(2, -1)
    key = (x << 32) | y
    height = x * .01 + y * .005
    assert overlap_height((key, height), (key, height - .2))['height_correction_m'] == pytest.approx(.2)
    held_out = (x // 10 + y // 10) % 2 == 0
    conflicting = height + np.where(held_out, .2, -.2)
    assert overlap_height((key, height), (key, conflicting))['height_correction_m'] == 0.
    assert overlap_height((key, height), (key, height - 1.))['height_correction_m'] == .50


def test_sweep_motion_rejects_an_odometry_dropout():
    odom = np.array([[0., 0., 0., 0., 0., 0., 0., 1.], [.6, 1., 0., 0., 0., 0., 0., 1.]])
    rotations = Slerp(odom[:, 0], Rotation.from_quat(odom[:, 4:]))
    mount = Rotation.identity(), np.zeros(3)
    assert sweep_to_map(np.array([[1., 0., 0.]]), np.array([0.]), np.array([10.]),
                        .5, odom[-1], odom, rotations, mount) is None
