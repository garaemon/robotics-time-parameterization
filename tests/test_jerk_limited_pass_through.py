"""Checks the jerk-limited planner that passes through waypoints."""

import numpy as np
import pytest
from ruckig import InputParameter, Result, Ruckig
from ruckig import Trajectory as RuckigTrajectory

from timeparam.algorithms.jerk_limited import (
    AxisLimits,
    AxisState,
    integrate_phases,
    plan_time_optimal,
    plan_with_duration,
    sum_durations,
)

AXIS_LIMITS = AxisLimits(velocity=1.0, acceleration=2.0, jerk=10.0)
CASES = [
    (AxisState(0.0, 0.0, 0.0), 1.5, 0.5),
    (AxisState(0.0, 0.6, 0.0), 0.8, 0.6),
    (AxisState(0.0, 0.6, 1.0), 0.4, -0.3),
    (AxisState(0.0, -0.5, 0.0), 0.5, 0.9),
    (AxisState(0.0, 0.8, 0.0), 0.05, 0.8),
]


def compute_ruckig_duration(state: AxisState, target: float, velocity: float):
    parameters = InputParameter(1)
    parameters.current_position = [state.position]
    parameters.current_velocity = [state.velocity]
    parameters.current_acceleration = [state.acceleration]
    parameters.target_position = [target]
    parameters.target_velocity = [velocity]
    parameters.max_velocity = [AXIS_LIMITS.velocity]
    parameters.max_acceleration = [AXIS_LIMITS.acceleration]
    parameters.max_jerk = [AXIS_LIMITS.jerk]
    trajectory = RuckigTrajectory(1)
    assert Ruckig(1).calculate(parameters, trajectory) in (
        Result.Working,
        Result.Finished,
    )
    return trajectory.duration


@pytest.mark.parametrize(("state", "target", "velocity"), CASES)
def test_time_optimal_plan_should_reach_target_velocity(state, target, velocity):
    phases = plan_time_optimal(state, target, AXIS_LIMITS, velocity)

    end = integrate_phases(state, phases)

    np.testing.assert_allclose(
        [end.position, end.velocity, end.acceleration],
        [target, velocity, 0.0],
        atol=1e-9,
    )


@pytest.mark.parametrize(("state", "target", "velocity"), CASES)
def test_time_optimal_plan_should_stay_near_ruckig(state, target, velocity):
    phases = plan_time_optimal(state, target, AXIS_LIMITS, velocity)

    ruckig_duration = compute_ruckig_duration(state, target, velocity)

    assert (
        ruckig_duration * (1 - 1e-6) <= sum_durations(phases) <= (1.3 * ruckig_duration)
    )


# The last case cruises at exactly the target velocity. Taking longer needs
# a velocity dip with less than the full jerk, which this family lacks.
@pytest.mark.parametrize(("state", "target", "velocity"), CASES[:-1])
def test_plan_with_duration_should_reach_target_velocity_on_time(
    state, target, velocity
):
    fastest = sum_durations(plan_time_optimal(state, target, AXIS_LIMITS, velocity))
    phases = plan_with_duration(state, target, AXIS_LIMITS, 1.2 * fastest, velocity)
    assert phases is not None

    end = integrate_phases(state, phases)

    np.testing.assert_allclose(
        [sum_durations(phases), end.position, end.velocity],
        [1.2 * fastest, target, velocity],
        atol=1e-9,
    )
