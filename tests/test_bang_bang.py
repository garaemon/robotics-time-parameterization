"""Checks that the library attains the bounds of lean/TimeParam/BangBang.lean."""

import numpy as np
import pytest

from timeparam import (
    KinematicLimits,
    NumericalIntegration,
    Problem,
    ReachabilityAnalysis,
    RuckigWaypoints,
)

DISTANCE = 2.0
INACTIVE_LIMIT = 1e3


def build_single_joint_problem(acceleration: float, jerk: float | None) -> Problem:
    return Problem(
        waypoints=np.array([[0.0], [DISTANCE]]),
        limits=KinematicLimits(
            velocity=[INACTIVE_LIMIT],
            acceleration=[acceleration],
            jerk=None if jerk is None else [jerk],
        ),
    )


@pytest.mark.parametrize("algorithm", [ReachabilityAnalysis(), NumericalIntegration()])
def test_time_optimal_methods_should_attain_acceleration_bound(algorithm):
    acceleration = 2.0
    problem = build_single_joint_problem(acceleration, jerk=None)

    duration = algorithm.parameterize(problem).trajectory.duration

    assert duration == pytest.approx(2 * np.sqrt(DISTANCE / acceleration), rel=1e-3)


def test_ruckig_should_attain_jerk_bound():
    jerk = 5.0
    problem = build_single_joint_problem(INACTIVE_LIMIT, jerk)

    duration = RuckigWaypoints().parameterize(problem).trajectory.duration

    assert duration == pytest.approx(np.cbrt(32 * DISTANCE / jerk), rel=1e-6)


def compute_ruckig_duration(velocity: float, acceleration: float, jerk: float) -> float:
    problem = Problem(
        waypoints=np.array([[0.0], [DISTANCE]]),
        limits=KinematicLimits(
            velocity=[velocity], acceleration=[acceleration], jerk=[jerk]
        ),
    )
    return RuckigWaypoints().parameterize(problem).trajectory.duration


def test_ruckig_should_attain_acceleration_saturated_bound():
    # lean/TimeParam/RestToRest.lean, displacement_le_acceleration_form.
    acceleration, jerk = 1.0, 10.0
    ratio = acceleration / jerk
    expected = ratio + np.sqrt(ratio**2 + 4 * DISTANCE / acceleration)

    duration = compute_ruckig_duration(INACTIVE_LIMIT, acceleration, jerk)

    assert duration == pytest.approx(expected, rel=1e-6)


def test_ruckig_should_attain_velocity_saturated_bound():
    # lean/TimeParam/RestToRest.lean, displacement_le_velocity_form.
    velocity, jerk = 0.5, 10.0
    expected = DISTANCE / velocity + 2 * np.sqrt(velocity / jerk)

    duration = compute_ruckig_duration(velocity, INACTIVE_LIMIT, jerk)

    assert duration == pytest.approx(expected, rel=1e-6)


def test_ruckig_should_attain_velocity_and_acceleration_saturated_bound():
    # lean/TimeParam/RestToRest.lean, displacement_le_velocity_acceleration_form.
    velocity, acceleration, jerk = 0.5, 1.0, 10.0
    expected = DISTANCE / velocity + velocity / acceleration + acceleration / jerk

    duration = compute_ruckig_duration(velocity, acceleration, jerk)

    assert duration == pytest.approx(expected, rel=1e-6)


def test_synchronized_ruckig_should_take_slowest_joint_duration():
    # lean/TimeParam/Synchronization.lean, synchronized_optimal.
    start, end = np.array([0.0, 0.5, -1.0]), np.array([1.5, -1.0, 0.2])
    limits = {
        "velocity": np.array([0.8, 1.5, 0.6]),
        "acceleration": np.array([2.0, 1.0, 3.0]),
        "jerk": np.array([10.0, 30.0, 5.0]),
    }
    joint_durations = [
        RuckigWaypoints()
        .parameterize(
            Problem(
                waypoints=np.array([[start[k]], [end[k]]]),
                limits=KinematicLimits(
                    **{name: values[[k]] for name, values in limits.items()}
                ),
            )
        )
        .trajectory.duration
        for k in range(3)
    ]

    synchronized = RuckigWaypoints().parameterize(
        Problem(waypoints=np.stack([start, end]), limits=KinematicLimits(**limits))
    )

    assert synchronized.trajectory.duration == pytest.approx(max(joint_durations))
