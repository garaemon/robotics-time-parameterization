"""Checks the jerk-limited planner against the ruckig library."""

import numpy as np
import pytest
from ruckig import InputParameter, Result, Ruckig
from ruckig import Trajectory as RuckigTrajectory

from timeparam import JerkLimitedWaypoints, KinematicLimits, Problem, RuckigWaypoints
from timeparam.algorithms.jerk_limited import (
    AxisLimits,
    AxisState,
    plan_time_optimal,
    plan_with_duration,
    sum_durations,
)

AXIS_LIMITS = AxisLimits(velocity=1.0, acceleration=2.0, jerk=10.0)
START_STATES = [
    AxisState(position=0.0, velocity=0.0, acceleration=0.0),
    AxisState(position=0.0, velocity=0.6, acceleration=0.0),
    AxisState(position=0.0, velocity=0.6, acceleration=1.5),
    AxisState(position=0.0, velocity=-0.8, acceleration=0.5),
    AxisState(position=0.0, velocity=0.9, acceleration=-1.8),
    AxisState(position=0.0, velocity=0.2, acceleration=-1.0),
]
TARGETS = [1.5, 0.3, 0.02, -0.4, -2.0]


def compute_ruckig_duration(state: AxisState, target: float) -> float:
    parameters = InputParameter(1)
    parameters.current_position = [state.position]
    parameters.current_velocity = [state.velocity]
    parameters.current_acceleration = [state.acceleration]
    parameters.target_position = [target]
    parameters.max_velocity = [AXIS_LIMITS.velocity]
    parameters.max_acceleration = [AXIS_LIMITS.acceleration]
    parameters.max_jerk = [AXIS_LIMITS.jerk]
    trajectory = RuckigTrajectory(1)
    assert Ruckig(1).calculate(parameters, trajectory) in (
        Result.Working,
        Result.Finished,
    )
    return trajectory.duration


def integrate_to_end(state: AxisState, phases) -> AxisState:
    from timeparam.algorithms.jerk_limited import integrate_phases

    return integrate_phases(state, phases)


@pytest.mark.parametrize("target", TARGETS)
def test_single_axis_plan_from_rest_should_match_ruckig_duration(target):
    state = START_STATES[0]

    phases = plan_time_optimal(state, target, AXIS_LIMITS)

    assert sum_durations(phases) == pytest.approx(
        compute_ruckig_duration(state, target), rel=1e-6
    )


@pytest.mark.parametrize("state", START_STATES)
@pytest.mark.parametrize("target", TARGETS)
def test_single_axis_plan_should_be_near_ruckig_duration(state, target):
    # The peak-cruise-brake family misses profiles that change velocity
    # slower than possible to fit the distance, so it can lose to ruckig
    # from a moving state, but never wins.
    reference = compute_ruckig_duration(state, target)

    duration = sum_durations(plan_time_optimal(state, target, AXIS_LIMITS))

    assert reference * (1 - 1e-9) <= duration <= reference * 1.3


@pytest.mark.parametrize("state", START_STATES)
@pytest.mark.parametrize("target", TARGETS)
def test_single_axis_plan_should_end_at_rest_on_target(state, target):
    phases = plan_time_optimal(state, target, AXIS_LIMITS)

    end = integrate_to_end(state, phases)

    np.testing.assert_allclose(
        [end.position, end.velocity, end.acceleration], [target, 0, 0], atol=1e-9
    )


@pytest.mark.parametrize("state", START_STATES)
def test_plan_with_longer_duration_should_take_that_duration(state):
    fastest = sum_durations(plan_time_optimal(state, 1.5, AXIS_LIMITS))

    phases = plan_with_duration(state, 1.5, AXIS_LIMITS, fastest + 1.0)

    assert phases is not None
    assert sum_durations(phases) == pytest.approx(fastest + 1.0, rel=1e-9)
    end = integrate_to_end(state, phases)
    np.testing.assert_allclose([end.position, end.velocity], [1.5, 0.0], atol=1e-9)


LIMITS = KinematicLimits(
    velocity=[1.0, 1.5, 2.0], acceleration=[2.0, 3.0, 4.0], jerk=[20.0, 30.0, 40.0]
)
WAYPOINTS = np.array([[0.0, 0.0, 0.0], [1.0, 0.5, -0.5], [1.5, 1.5, 0.0]])


def test_rest_segments_should_follow_straight_lines():
    result = JerkLimitedWaypoints().parameterize(
        Problem(waypoints=WAYPOINTS, limits=LIMITS)
    )
    samples = result.trajectory.sample(np.linspace(0, 0.3, 20))

    offsets = samples.positions - WAYPOINTS[0]
    direction = (WAYPOINTS[1] - WAYPOINTS[0]) / np.linalg.norm(WAYPOINTS[1])
    residual = offsets - np.outer(offsets @ direction, direction)
    np.testing.assert_allclose(residual, 0.0, atol=1e-9)


def test_rest_problem_should_match_ruckig_when_one_joint_limits():
    # The first joint limits velocity, acceleration, and jerk, so ruckig's
    # phase synchronization keeps the straight line too.
    problem = Problem(waypoints=WAYPOINTS, limits=LIMITS)

    ours = JerkLimitedWaypoints().parameterize(problem).trajectory.duration
    reference = RuckigWaypoints().parameterize(problem).trajectory.duration

    assert ours == pytest.approx(reference, rel=1e-6)


@pytest.mark.parametrize(
    "algorithm", [JerkLimitedWaypoints(), RuckigWaypoints()], ids=lambda a: a.name
)
def test_moving_start_should_continue_velocity_and_acceleration(algorithm):
    velocity = np.array([0.5, -0.3, 0.2])
    acceleration = np.array([1.0, 0.5, -1.0])
    problem = Problem(
        waypoints=WAYPOINTS,
        limits=LIMITS,
        initial_velocity=velocity,
        initial_acceleration=acceleration,
    )

    start = algorithm.parameterize(problem).trajectory.sample(np.array([0.0]))

    np.testing.assert_allclose(start.velocities[0], velocity, atol=1e-9)
    np.testing.assert_allclose(start.accelerations[0], acceleration, atol=1e-9)


def test_moving_start_should_stay_near_ruckig_duration():
    velocity = np.array([0.5, -0.3, 0.2])
    problem = Problem(waypoints=WAYPOINTS, limits=LIMITS, initial_velocity=velocity)

    ours = JerkLimitedWaypoints().parameterize(problem).trajectory.duration
    reference = RuckigWaypoints().parameterize(problem).trajectory.duration

    assert reference * (1 - 1e-9) <= ours <= reference * 1.02


def test_moving_start_should_end_every_axis_at_first_waypoint():
    velocity = np.array([0.5, -0.3, 0.2])
    problem = Problem(waypoints=WAYPOINTS[:2], limits=LIMITS, initial_velocity=velocity)
    trajectory = JerkLimitedWaypoints().parameterize(problem).trajectory

    end = trajectory.sample(np.array([trajectory.duration]))

    np.testing.assert_allclose(end.positions[0], WAYPOINTS[1], atol=1e-9)
    np.testing.assert_allclose(end.velocities[0], 0.0, atol=1e-9)
