import numpy as np
import pytest

from timeparam.path import CircularBlendPath, SplinePath

WAYPOINTS = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [2.0, 1.5]])


def compute_finite_difference(path, s_values, order):
    step = 1e-6
    upper = path.evaluate(s_values + step, order - 1)
    lower = path.evaluate(s_values - step, order - 1)
    return (upper - lower) / (2 * step)


def test_spline_path_should_pass_through_waypoints():
    path = SplinePath(WAYPOINTS)
    knot_positions = path.evaluate(path.breakpoints)
    np.testing.assert_allclose(knot_positions, WAYPOINTS, atol=1e-12)


@pytest.mark.parametrize("order", [1, 2])
def test_spline_path_derivatives_should_match_finite_differences(order):
    path = SplinePath(WAYPOINTS)
    s_values = np.linspace(0.1, path.length - 0.1, 7)
    np.testing.assert_allclose(
        path.evaluate(s_values, order),
        compute_finite_difference(path, s_values, order),
        atol=1e-5,
    )


def test_spline_path_with_two_waypoints_should_be_straight():
    path = SplinePath(np.array([[0.0, 0.0], [3.0, 4.0]]))
    np.testing.assert_allclose(path.evaluate(np.array([2.5])), [[1.5, 2.0]])


def test_blend_path_should_start_and_end_at_waypoints():
    path = CircularBlendPath(WAYPOINTS, max_deviation=0.1)
    endpoints = path.evaluate(np.array([0.0, path.length]))
    np.testing.assert_allclose(endpoints, WAYPOINTS[[0, -1]], atol=1e-12)


def test_blend_path_should_stay_within_max_deviation_of_corners():
    max_deviation = 0.1
    path = CircularBlendPath(WAYPOINTS, max_deviation=max_deviation)
    positions = path.evaluate(np.linspace(0.0, path.length, 5001))
    for corner in WAYPOINTS[1:-1]:
        closest_distance = np.min(np.linalg.norm(positions - corner, axis=1))
        assert closest_distance <= max_deviation + 1e-6


def test_blend_path_should_have_unit_speed_parameterization():
    path = CircularBlendPath(WAYPOINTS, max_deviation=0.1)
    tangents = path.evaluate(np.linspace(0.0, path.length, 101), order=1)
    np.testing.assert_allclose(np.linalg.norm(tangents, axis=1), 1.0, atol=1e-9)


@pytest.mark.parametrize("order", [1, 2, 3])
def test_blend_path_derivatives_should_match_finite_differences(order):
    path = CircularBlendPath(WAYPOINTS, max_deviation=0.1)
    segment_middles = 0.5 * (path.breakpoints[:-1] + path.breakpoints[1:])
    np.testing.assert_allclose(
        path.evaluate(segment_middles, order),
        compute_finite_difference(path, segment_middles, order),
        atol=1e-5,
    )
