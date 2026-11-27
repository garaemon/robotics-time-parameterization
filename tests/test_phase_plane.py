import numpy as np

from timeparam.algorithms.totg import TimeOptimalTrajectoryGeneration
from timeparam.limits import KinematicLimits
from timeparam.path import CircularBlendPath, SplinePath
from timeparam.phase_plane import (
    MIN_PIECE_INTERVAL_COUNT,
    build_control_lines,
    build_kinematic_constraints,
    build_path_grid,
    compute_control_bounds,
    compute_feasible_interval,
    compute_maximum_velocity_curve,
)
from timeparam.problem import Problem

STRAIGHT_PATH = SplinePath(np.array([[0.0, 0.0], [3.0, 4.0]]))
LIMITS = KinematicLimits(velocity=[1.5, 2.0], acceleration=[3.0, 8.0])
# The corner at the third waypoint turns by about 160 degrees, so its blend arc
# is far shorter than a uniform grid interval.
SHARP_CORNER_WAYPOINTS = np.array(
    [[-1.6, -0.9], [-0.6, 2.0], [0.0, -1.8], [0.5, -0.7], [1.6, 0.8]]
)


def test_grid_should_include_path_breakpoints():
    path = CircularBlendPath(np.array([[0, 0], [1, 0], [1, 1.0]]), 0.1)
    grid = build_path_grid(path, interval_count=10)
    assert np.all(np.isin(path.breakpoints, grid))


def test_grid_should_split_every_short_piece():
    path = CircularBlendPath(SHARP_CORNER_WAYPOINTS, 0.1)
    grid = build_path_grid(path, interval_count=100)
    pieces = zip(path.breakpoints[:-1], path.breakpoints[1:], strict=True)
    counts = [np.count_nonzero((grid > start) & (grid <= end)) for start, end in pieces]
    assert min(counts) >= MIN_PIECE_INTERVAL_COUNT


def test_grid_should_keep_uniform_points_of_long_pieces():
    grid = build_path_grid(STRAIGHT_PATH, interval_count=10)
    np.testing.assert_allclose(grid, np.linspace(0.0, STRAIGHT_PATH.length, 11))


def test_totg_should_pass_a_sharp_corner_on_a_coarse_grid():
    limits = KinematicLimits(velocity=[2.0, 2.0], acceleration=[2.0, 2.0])
    problem = Problem(SHARP_CORNER_WAYPOINTS, limits)
    result = TimeOptimalTrajectoryGeneration(interval_count=100).parameterize(problem)
    assert np.isfinite(result.trajectory.duration)


def test_left_coefficients_at_arc_end_should_keep_arc_curvature():
    path = CircularBlendPath(np.array([[0, 0], [1, 0], [1, 1.0]]), 0.1)
    grid = build_path_grid(path, interval_count=10)
    constraints = build_kinematic_constraints(path, LIMITS, grid)
    arc_end_index = int(np.flatnonzero(np.isclose(grid, path.breakpoints[2]))[0])
    left_curvature = np.linalg.norm(constraints.left_x_coefficients[arc_end_index])
    assert left_curvature > 1.0


def test_mvc_of_straight_path_should_equal_squared_velocity_limit():
    grid = build_path_grid(STRAIGHT_PATH, interval_count=10)
    constraints = build_kinematic_constraints(STRAIGHT_PATH, LIMITS, grid)
    # Direction (0.6, 0.8) caps sdot at min(1.5 / 0.6, 2.0 / 0.8) = 2.5.
    np.testing.assert_allclose(compute_maximum_velocity_curve(constraints), 6.25)


def test_control_bounds_of_straight_path_should_be_acceleration_limit():
    grid = build_path_grid(STRAIGHT_PATH, interval_count=10)
    constraints = build_kinematic_constraints(STRAIGHT_PATH, LIMITS, grid)
    bounds = compute_control_bounds(build_control_lines(constraints, 3), np.zeros(1))
    # Direction (0.6, 0.8) caps sddot at min(3.0 / 0.6, 8.0 / 0.8) = 5.
    np.testing.assert_allclose([bounds.lower[0], bounds.upper[0]], [-5.0, 5.0])


def test_control_bounds_should_mark_states_above_mvc_infeasible():
    grid = build_path_grid(STRAIGHT_PATH, interval_count=10)
    constraints = build_kinematic_constraints(STRAIGHT_PATH, LIMITS, grid)
    bounds = compute_control_bounds(
        build_control_lines(constraints, 3), np.array([7.0])
    )
    assert not bounds.feasible[0]


def test_feasible_interval_on_curved_path_should_match_dense_search():
    path = SplinePath(np.array([[0.0, 0.0], [1.0, 0.2], [1.2, 1.0]]))
    grid = build_path_grid(path, interval_count=20)
    constraints = build_kinematic_constraints(path, LIMITS, grid)
    lines = build_control_lines(constraints, 10)
    interval = compute_feasible_interval(lines)
    candidates = np.linspace(0.0, 2 * interval.upper, 20001)
    feasible = compute_control_bounds(lines, candidates).feasible
    np.testing.assert_allclose(candidates[feasible].max(), interval.upper, rtol=1e-3)
