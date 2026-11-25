from dataclasses import dataclass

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
    RuckigWaypoints,
    TimeOptimalTrajectoryGeneration,
    TimeParameterizer,
    ToppraLibrary,
    compute_limit_usage,
)

LIMITS = KinematicLimits(
    velocity=[1.0, 1.5, 2.0], acceleration=[2.0, 3.0, 4.0], jerk=[20.0, 30.0, 40.0]
)
CURVED_PROBLEM = Problem(
    waypoints=np.array(
        [[0.0, 0.0, 0.0], [1.0, 0.5, -0.5], [1.5, 1.5, 0.0], [0.5, 2.0, 1.0]]
    ),
    limits=LIMITS,
)


@dataclass(frozen=True)
class AlgorithmCase:
    algorithm: TimeParameterizer
    # Largest allowed ratio of the peak joint velocity or acceleration to the
    # limit. Discretized methods enforce limits only at grid points. None
    # means the algorithm does not bound the interpolated motion at all.
    limit_tolerance: float | None


TIME_OPTIMAL_CASES = [
    AlgorithmCase(ReachabilityAnalysis(), 1.01),
    AlgorithmCase(ConvexOptimization(), 1.01),
    AlgorithmCase(NumericalIntegration(), 1.01),
    AlgorithmCase(ToppraLibrary(), 1.01),
]
ALL_CASES = [
    *TIME_OPTIMAL_CASES,
    AlgorithmCase(TimeOptimalTrajectoryGeneration(), 1.01),
    # IPTP checks finite-difference accelerations at waypoints only. The
    # quintic interpolation between waypoints overshoots by more than 2x on
    # CURVED_PROBLEM; see test_iptp_should_respect_limits_at_waypoints.
    AlgorithmCase(IterativeParabolicTimeParameterization(), None),
    AlgorithmCase(IterativeSplineParameterization(), 1.01),
    AlgorithmCase(RuckigWaypoints(), 1.001),
]


def identify_case(case: AlgorithmCase) -> str:
    return case.algorithm.name


@pytest.mark.parametrize("case", ALL_CASES, ids=identify_case)
def test_trajectory_should_start_at_first_waypoint_at_rest(case):
    result = case.algorithm.parameterize(CURVED_PROBLEM)
    start = result.trajectory.sample(np.array([0.0]))
    np.testing.assert_allclose(
        start.positions[0], CURVED_PROBLEM.waypoints[0], atol=1e-6
    )
    np.testing.assert_allclose(start.velocities[0], 0.0, atol=1e-6)


@pytest.mark.parametrize("case", ALL_CASES, ids=identify_case)
def test_trajectory_should_end_at_last_waypoint_at_rest(case):
    result = case.algorithm.parameterize(CURVED_PROBLEM)
    end = result.trajectory.sample(np.array([result.trajectory.duration]))
    np.testing.assert_allclose(
        end.positions[0], CURVED_PROBLEM.waypoints[-1], atol=1e-6
    )
    np.testing.assert_allclose(end.velocities[0], 0.0, atol=1e-6)


BOUNDED_CASES = [case for case in ALL_CASES if case.limit_tolerance is not None]


@pytest.mark.parametrize("case", BOUNDED_CASES, ids=identify_case)
def test_trajectory_should_respect_velocity_limits(case):
    result = case.algorithm.parameterize(CURVED_PROBLEM)
    usage = compute_limit_usage(result.trajectory, LIMITS)
    assert usage.velocity <= case.limit_tolerance


@pytest.mark.parametrize("case", BOUNDED_CASES, ids=identify_case)
def test_trajectory_should_respect_acceleration_limits(case):
    result = case.algorithm.parameterize(CURVED_PROBLEM)
    usage = compute_limit_usage(result.trajectory, LIMITS)
    assert usage.acceleration <= case.limit_tolerance


def test_iptp_should_respect_limits_at_waypoints():
    algorithm = IterativeParabolicTimeParameterization()
    result = algorithm.parameterize(CURVED_PROBLEM)
    waypoint_times = result.trajectory.waypoint_times
    states = result.trajectory.sample(waypoint_times)
    # MoveIt accepts 0.01 rad/s^2 above the limit (ROUNDING_THRESHOLD).
    assert np.all(np.abs(states.accelerations) <= LIMITS.acceleration + 0.01)


def compute_trapezoid_duration(distance: float, velocity: float, acceleration: float):
    if distance >= velocity**2 / acceleration:
        return distance / velocity + velocity / acceleration
    return 2.0 * np.sqrt(distance / acceleration)


@pytest.mark.parametrize(
    "case",
    [*TIME_OPTIMAL_CASES, AlgorithmCase(TimeOptimalTrajectoryGeneration(), 1.02)],
    ids=identify_case,
)
def test_straight_line_duration_should_match_trapezoidal_profile(case):
    problem = Problem(
        waypoints=np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]]), limits=LIMITS
    )
    result = case.algorithm.parameterize(problem)
    expected = compute_trapezoid_duration(2.0, velocity=1.0, acceleration=2.0)
    np.testing.assert_allclose(result.trajectory.duration, expected, rtol=0.01)


@pytest.mark.parametrize("case", TIME_OPTIMAL_CASES[1:], ids=identify_case)
def test_time_optimal_methods_should_agree_with_reachability_analysis(case):
    reference = ReachabilityAnalysis().parameterize(CURVED_PROBLEM)
    result = case.algorithm.parameterize(CURVED_PROBLEM)
    np.testing.assert_allclose(
        result.trajectory.duration, reference.trajectory.duration, rtol=0.02
    )


@pytest.mark.parametrize("interval_count", [50, 100, 400])
def test_greedy_pass_should_never_beat_convex_program(interval_count):
    # Both solve the same discretized problem. The convex program is a global
    # optimum (lean/TimeParam/Convexity.lean). The greedy pass can lose near
    # zero-inertia points (lean/TimeParam/GreedyCounterexample.lean).
    greedy = ReachabilityAnalysis(interval_count).parameterize(CURVED_PROBLEM)
    convex = ConvexOptimization(interval_count).parameterize(CURVED_PROBLEM)
    assert greedy.trajectory.duration >= convex.trajectory.duration - 1e-6


@pytest.mark.parametrize("interval_count", [25, 50, 100, 200])
def test_greedy_loss_should_shrink_with_step(interval_count):
    # lean/TimeParam/GreedyStability.lean bounds the loss by a constant times
    # the step when monotonicity fails only near zero-inertia points.
    greedy = ReachabilityAnalysis(interval_count).parameterize(CURVED_PROBLEM)
    convex = ConvexOptimization(interval_count).parameterize(CURVED_PROBLEM)
    loss = greedy.trajectory.duration - convex.trajectory.duration
    assert loss <= 0.1 / interval_count


def test_ruckig_should_respect_jerk_limits():
    result = RuckigWaypoints().parameterize(CURVED_PROBLEM)
    usage = compute_limit_usage(result.trajectory, LIMITS)
    assert usage.jerk <= 1.01
