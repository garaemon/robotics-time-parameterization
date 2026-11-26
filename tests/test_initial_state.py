"""Checks the algorithms that can start from a moving state."""

import numpy as np
import pytest

from timeparam import (
    ConvexOptimization,
    IterativeParabolicTimeParameterization,
    IterativeSplineParameterization,
    KinematicLimits,
    NumericalIntegration,
    Problem,
    ReachabilityAnalysis,
    TimeOptimalTrajectoryGeneration,
)

LIMITS = KinematicLimits(velocity=[1.0, 1.5], acceleration=[2.0, 3.0])
WAYPOINTS = np.array([[0.0, 0.0], [0.6, 0.3], [1.0, 1.0], [0.4, 1.5]])
INITIAL_VELOCITY = np.array([0.3, 0.2])
MOVING_PROBLEM = Problem(
    waypoints=WAYPOINTS, limits=LIMITS, initial_velocity=INITIAL_VELOCITY
)


def sample_start_velocity(algorithm) -> np.ndarray:
    result = algorithm.parameterize(MOVING_PROBLEM)
    return result.trajectory.sample(np.array([0.0])).velocities[0]


def test_problem_should_reject_initial_velocity_of_wrong_size():
    with pytest.raises(ValueError):
        Problem(waypoints=WAYPOINTS, limits=LIMITS, initial_velocity=[0.1])


def test_problem_should_start_at_rest_by_default():
    problem = Problem(waypoints=WAYPOINTS, limits=LIMITS)

    assert not problem.starts_moving


def test_resolved_path_should_leave_along_initial_velocity():
    path = MOVING_PROBLEM.resolve_path()

    tangent = path.evaluate(np.array([0.0]), 1)[0]

    np.testing.assert_allclose(
        tangent, INITIAL_VELOCITY / np.linalg.norm(INITIAL_VELOCITY), atol=1e-12
    )


@pytest.mark.parametrize(
    "algorithm",
    [
        ReachabilityAnalysis(),
        ConvexOptimization(),
        NumericalIntegration(),
        IterativeSplineParameterization(),
    ],
    ids=lambda algorithm: algorithm.name,
)
def test_algorithm_should_continue_initial_velocity(algorithm):
    np.testing.assert_allclose(
        sample_start_velocity(algorithm), INITIAL_VELOCITY, atol=1e-4
    )


@pytest.mark.parametrize(
    "algorithm",
    [TimeOptimalTrajectoryGeneration(), IterativeParabolicTimeParameterization()],
    ids=lambda algorithm: algorithm.name,
)
def test_rest_only_algorithm_should_ignore_initial_velocity(algorithm):
    np.testing.assert_allclose(sample_start_velocity(algorithm), 0.0, atol=1e-9)


def test_too_fast_start_should_be_slowed_to_controllable_speed():
    fast = Problem(
        waypoints=WAYPOINTS, limits=LIMITS, initial_velocity=INITIAL_VELOCITY * 50
    )

    result = ReachabilityAnalysis().parameterize(fast)

    start = result.trajectory.sample(np.array([0.0])).velocities[0]
    assert np.all(np.abs(start) <= LIMITS.velocity + 1e-9)


def test_moving_start_should_reach_end_at_rest():
    result = ReachabilityAnalysis().parameterize(MOVING_PROBLEM)

    end = result.trajectory.sample(np.array([result.trajectory.duration]))

    np.testing.assert_allclose(end.positions[0], WAYPOINTS[-1], atol=1e-6)
