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
