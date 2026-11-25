"""Helpers for the algorithms that time a list of waypoints, such as IPTP."""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from timeparam.problem import ParameterizationResult, Problem
from timeparam.trajectory import QuinticWaypointTrajectory


@dataclass(frozen=True)
class TimedWaypoints:
    """Waypoints with time stamps, velocities, and accelerations.

    State arrays have shape (len(times), dof).
    """

    times: NDArray[np.float64]
    positions: NDArray[np.float64]
    velocities: NDArray[np.float64]
    accelerations: NDArray[np.float64]


def sample_problem_waypoints(problem: Problem, sample_count: int | None) -> NDArray:
    """Returns `sample_count` points evenly spaced in s along the problem path.

    MoveIt planners return dense waypoints, and IPTP and ISP interpolate
    them in joint space. Sampling the problem path gives them roughly the
    same geometry as the path-based algorithms. None returns the raw
    waypoints instead.
    """
    if sample_count is None:
        return problem.waypoints.copy()
    path = problem.resolve_path()
    return path.evaluate(np.linspace(0.0, path.length, sample_count))


def build_waypoint_result(
    algorithm: str, timed: TimedWaypoints, computation_time: float
) -> ParameterizationResult:
    """Returns a result that interpolates the timed waypoints with quintics."""
    return ParameterizationResult(
        algorithm=algorithm,
        trajectory=QuinticWaypointTrajectory(
            timed.times, timed.positions, timed.velocities, timed.accelerations
        ),
        computation_time=computation_time,
    )
