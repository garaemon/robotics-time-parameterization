"""Checks the classical fixed-shape time scalings along the spline path."""

import numpy as np
import pytest

from timeparam import (
    KinematicLimits,
    Problem,
    QuinticTimeScaling,
    ReachabilityAnalysis,
    TrapezoidalTimeScaling,
    compute_limit_usage,
)
from timeparam.algorithms.fixed_time_scaling import QuinticShape, TrapezoidalShape

LIMITS = KinematicLimits(
    velocity=[1.0, 1.5, 2.0], acceleration=[2.0, 3.0, 4.0], jerk=[20.0, 30.0, 40.0]
)
PROBLEM = Problem(
    waypoints=np.array(
        [[0.0, 0.0, 0.0], [1.0, 0.5, -0.5], [1.5, 1.5, 0.0], [0.5, 2.0, 1.0]]
    ),
    limits=LIMITS,
)
ALGORITHMS = [QuinticTimeScaling(), TrapezoidalTimeScaling()]
SHAPES = [QuinticShape(), TrapezoidalShape(blend_fraction=0.3)]


def sample_ends(algorithm):
    trajectory = algorithm.parameterize(PROBLEM).trajectory
    return trajectory.sample(np.array([0.0, trajectory.duration]))


@pytest.mark.parametrize("shape", SHAPES, ids=lambda shape: type(shape).__name__)
def test_shape_should_go_from_zero_to_one(shape):
    values = shape.evaluate(np.array([0.0, 1.0]), 0)

    np.testing.assert_allclose(values, [0.0, 1.0], atol=1e-12)


@pytest.mark.parametrize("shape", SHAPES, ids=lambda shape: type(shape).__name__)
def test_shape_derivative_should_match_finite_difference(shape):
    times = np.linspace(0.05, 0.95, 7)
    step = 1e-6

    difference = (shape.evaluate(times + step, 0) - shape.evaluate(times - step, 0)) / (
        2 * step
    )

    np.testing.assert_allclose(shape.evaluate(times, 1), difference, atol=1e-6)


@pytest.mark.parametrize("shape", SHAPES, ids=lambda shape: type(shape).__name__)
def test_shape_should_be_monotonic(shape):
    values = shape.evaluate(np.linspace(0.0, 1.0, 101), 0)

    assert np.all(np.diff(values) > 0.0)


@pytest.mark.parametrize("algorithm", ALGORITHMS, ids=lambda a: a.name)
def test_scaling_should_start_and_end_at_waypoints(algorithm):
    ends = sample_ends(algorithm)

    np.testing.assert_allclose(ends.positions, PROBLEM.waypoints[[0, -1]], atol=1e-9)


@pytest.mark.parametrize("algorithm", ALGORITHMS, ids=lambda a: a.name)
def test_scaling_should_start_and_end_at_rest(algorithm):
    ends = sample_ends(algorithm)

    np.testing.assert_allclose(ends.velocities, 0.0, atol=1e-12)


@pytest.mark.parametrize("algorithm", ALGORITHMS, ids=lambda a: a.name)
def test_scaling_should_respect_velocity_and_acceleration_limits(algorithm):
    trajectory = algorithm.parameterize(PROBLEM).trajectory

    usage = compute_limit_usage(trajectory, LIMITS)

    assert max(usage.velocity, usage.acceleration) <= 1.01


@pytest.mark.parametrize("algorithm", ALGORITHMS, ids=lambda a: a.name)
def test_scaling_should_reach_a_limit(algorithm):
    trajectory = algorithm.parameterize(PROBLEM).trajectory

    usage = compute_limit_usage(trajectory, LIMITS)

    assert max(usage.velocity, usage.acceleration, usage.jerk or 0.0) >= 0.97


@pytest.mark.parametrize("algorithm", ALGORITHMS, ids=lambda a: a.name)
def test_scaling_should_be_slower_than_time_optimal(algorithm):
    optimal = ReachabilityAnalysis().parameterize(PROBLEM).trajectory.duration

    duration = algorithm.parameterize(PROBLEM).trajectory.duration

    assert duration > optimal


def test_quintic_scaling_should_respect_jerk_limit():
    trajectory = QuinticTimeScaling().parameterize(PROBLEM).trajectory

    usage = compute_limit_usage(trajectory, LIMITS)

    assert usage.jerk is not None and usage.jerk <= 1.01


def test_quintic_scaling_should_start_with_zero_acceleration():
    ends = sample_ends(QuinticTimeScaling())

    np.testing.assert_allclose(ends.accelerations, 0.0, atol=1e-12)


def test_trapezoid_should_pick_a_blend_no_slower_than_fixed_ones():
    durations = [
        TrapezoidalTimeScaling(blend_fraction=fraction)
        .parameterize(PROBLEM)
        .trajectory.duration
        for fraction in (0.1, 0.25, 0.5)
    ]

    best = TrapezoidalTimeScaling().parameterize(PROBLEM).trajectory.duration

    assert best <= min(durations) + 1e-9


@pytest.mark.parametrize("algorithm", ALGORITHMS, ids=lambda a: a.name)
def test_phase_profile_should_stop_at_both_ends(algorithm):
    profile = algorithm.parameterize(PROBLEM).phase_profile

    assert profile is not None
    np.testing.assert_allclose(profile.squared_speeds[[0, -1]], 0.0, atol=1e-12)


@pytest.mark.parametrize("algorithm", ALGORITHMS, ids=lambda a: a.name)
def test_phase_profile_should_match_trajectory_velocity(algorithm):
    result = algorithm.parameterize(PROBLEM)
    profile = result.phase_profile
    assert profile is not None and result.path is not None
    trajectory = result.trajectory
    times = np.linspace(0.0, trajectory.duration, 20001)
    samples = trajectory.sample(times)
    middle = len(profile.grid) // 2
    position = result.path.evaluate(profile.grid[middle : middle + 1], 0)[0]
    closest = int(np.argmin(np.linalg.norm(samples.positions - position, axis=1)))

    expected = (
        result.path.evaluate(profile.grid[middle : middle + 1], 1)[0]
        * (profile.speeds[middle])
    )

    np.testing.assert_allclose(samples.velocities[closest], expected, atol=2e-3)
