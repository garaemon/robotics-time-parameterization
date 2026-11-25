"""Jerk-limited motion through waypoints with the `ruckig` library.

Ruckig (Berscheid and Kroger, RSS 2021) plans time-optimal jerk-limited
motion between two states. The free Community Version handles intermediate
waypoints only through a cloud API, so this wrapper plans one rest-to-rest
motion per segment. Phase synchronization keeps each segment on the straight
line between its waypoints. Requires the `external` extra.
"""

import time
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

from timeparam.problem import ParameterizationResult, Problem
from timeparam.trajectory import TrajectorySamples


@dataclass(frozen=True)
class RuckigWaypoints:
    """Stop-and-go Ruckig motion through the raw problem waypoints.

    When the limits have no jerk bound, the jerk limit defaults to
    `default_jerk_ratio` times the acceleration limit (1/s).
    """

    default_jerk_ratio: float = 10.0

    @property
    def name(self) -> str:
        return "Ruckig"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        limits = problem.limits
        jerk = (
            limits.jerk
            if limits.jerk is not None
            else self.default_jerk_ratio * limits.acceleration
        )
        segments = [
            plan_rest_to_rest(start, end, limits.velocity, limits.acceleration, jerk)
            for start, end in zip(
                problem.waypoints[:-1], problem.waypoints[1:], strict=True
            )
        ]
        return ParameterizationResult(
            algorithm=self.name,
            trajectory=SegmentedRuckigTrajectory(segments, problem.dof),
            computation_time=time.perf_counter() - start_time,
        )


def plan_rest_to_rest(
    start: NDArray[np.float64],
    end: NDArray[np.float64],
    velocity: NDArray[np.float64],
    acceleration: NDArray[np.float64],
    jerk: NDArray[np.float64],
):
    """Returns the Ruckig trajectory from `start` to `end`, at rest at both."""
    from ruckig import InputParameter, Result, Ruckig, Synchronization
    from ruckig import Trajectory as RuckigTrajectory

    dof = start.shape[0]
    parameters = InputParameter(dof)
    parameters.current_position = start.tolist()
    parameters.target_position = end.tolist()
    parameters.max_velocity = velocity.tolist()
    parameters.max_acceleration = acceleration.tolist()
    parameters.max_jerk = jerk.tolist()
    parameters.synchronization = Synchronization.Phase
    trajectory = RuckigTrajectory(dof)
    status = Ruckig(dof).calculate(parameters, trajectory)
    if status not in (Result.Working, Result.Finished):
        raise ValueError(f"Ruckig failed with {status}")
    return trajectory


class SegmentedRuckigTrajectory:
    """Ruckig segments played back to back."""

    def __init__(self, segments: list, dof: int) -> None:
        self._segments = segments
        self._dof = dof
        durations = [segment.duration for segment in segments]
        self._segment_starts = np.concatenate([[0.0], np.cumsum(durations)])

    @property
    def duration(self) -> float:
        return float(self._segment_starts[-1])

    def sample(self, times: ArrayLike) -> TrajectorySamples:
        clipped_times = np.clip(np.atleast_1d(np.asarray(times, float)), 0, None)
        clipped_times = np.minimum(clipped_times, self.duration)
        indices = np.clip(
            np.searchsorted(self._segment_starts, clipped_times, side="right") - 1,
            0,
            len(self._segments) - 1,
        )
        states = [
            self._segments[index].at_time(moment - self._segment_starts[index])
            for index, moment in zip(indices, clipped_times, strict=True)
        ]
        return TrajectorySamples(
            times=clipped_times,
            positions=np.array([state[0] for state in states]),
            velocities=np.array([state[1] for state in states]),
            accelerations=np.array([state[2] for state in states]),
        )
