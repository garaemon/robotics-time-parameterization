"""IPTP: Iterative Parabolic Time Parameterization from ROS / MoveIt.

A line-by-line port of `iterative_time_parameterization.cpp` (MoveIt 2,
Humble branch):
https://github.com/moveit/moveit2/blob/humble/moveit_core/trajectory_processing/src/iterative_time_parameterization.cpp

The method checks limits only at waypoints with finite differences, so the
interpolated motion between waypoints can exceed them.
"""

import time
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from timeparam.algorithms.waypoints import (
    TimedWaypoints,
    build_waypoint_result,
    sample_problem_waypoints,
)
from timeparam.problem import ParameterizationResult, Problem

# MoveIt accepts accelerations up to this much above the limit (rad/s^2).
ROUNDING_THRESHOLD = 0.01
# findT1 and findT2 stretch an interval by this factor per step.
STRETCH_FACTOR = 1.01


@dataclass(frozen=True)
class IterativeParabolicTimeParameterization:
    """IPTP with MoveIt's defaults: 100 iterations, at most 0.01 s per update."""

    sample_count: int | None = 50
    max_iterations: int = 100
    max_time_change_per_iteration: float = 0.01

    @property
    def name(self) -> str:
        return "IPTP"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        positions = sample_problem_waypoints(problem, self.sample_count)
        time_differences = compute_velocity_limited_durations(
            positions, problem.limits.velocity
        )
        stretched = stretch_for_acceleration(
            positions,
            time_differences,
            problem.limits.acceleration,
            self.max_iterations,
            self.max_time_change_per_iteration,
        )
        timed = compute_waypoint_states(positions, stretched)
        return build_waypoint_result(self.name, timed, time.perf_counter() - start_time)


def compute_velocity_limited_durations(
    positions: NDArray[np.float64], velocity_limits: NDArray[np.float64]
) -> NDArray[np.float64]:
    """Returns the shortest duration of each segment that the velocity
    limits allow (applyVelocityConstraints)."""
    return np.max(np.abs(np.diff(positions, axis=0)) / velocity_limits, axis=1)


def stretch_for_acceleration(
    positions: NDArray[np.float64],
    initial_durations: NDArray[np.float64],
    acceleration_limits: NDArray[np.float64],
    max_iterations: int,
    max_time_change: float,
) -> NDArray[np.float64]:
    """Returns segment durations lengthened until the finite-difference
    acceleration at every waypoint is within limits
    (applyAccelerationConstraints).

    Each iteration sweeps every joint forward, then backward. A forward
    visit lengthens the segment after the waypoint, a backward visit the
    segment before it.
    """
    durations = initial_durations.copy()
    point_count = positions.shape[0]
    for _ in range(max_iterations):
        update_count = 0
        for joint in range(positions.shape[1]):
            for backwards in (False, True):
                for offset in range(point_count - 1):
                    index = point_count - 1 - offset if backwards else offset
                    update_count += relax_waypoint(
                        positions[:, joint],
                        durations,
                        index,
                        backwards,
                        float(acceleration_limits[joint]),
                        max_time_change,
                    )
        if update_count == 0:
            break
    return durations


def relax_waypoint(
    joint_positions: NDArray[np.float64],
    durations: NDArray[np.float64],
    index: int,
    backwards: bool,
    acceleration_limit: float,
    max_time_change: float,
) -> int:
    """Lengthens one segment next to waypoint `index` in place if needed.

    Returns 1 when `durations` changed and 0 otherwise. End points mirror
    their only neighbor, which makes the velocity there zero.
    """
    last = joint_positions.shape[0] - 1
    previous_index = index - 1 if index > 0 else index + 1
    next_index = index + 1 if index < last else index - 1
    before = joint_positions[index] - joint_positions[previous_index]
    after = joint_positions[next_index] - joint_positions[index]
    before_duration = durations[index - 1] if index > 0 else durations[index]
    after_duration = durations[index] if index < last else durations[index - 1]
    if before_duration == 0.0 or after_duration == 0.0:
        return 0
    acceleration = compute_finite_difference_acceleration(
        before, after, before_duration, after_duration
    )
    if abs(acceleration) <= acceleration_limit + ROUNDING_THRESHOLD:
        return 0
    if not backwards:
        durations[index] = min(
            after_duration + max_time_change,
            find_stretched_duration(
                before,
                after,
                before_duration,
                after_duration,
                acceleration_limit,
                False,
            ),
        )
    else:
        durations[index - 1] = min(
            before_duration + max_time_change,
            find_stretched_duration(
                before, after, before_duration, after_duration, acceleration_limit, True
            ),
        )
    return 1


def compute_finite_difference_acceleration(
    before: float, after: float, before_duration: float, after_duration: float
) -> float:
    """Returns 2 (v2 - v1) / (dt1 + dt2) for the two segment velocities."""
    return (
        2.0
        * (after / after_duration - before / before_duration)
        / (before_duration + after_duration)
    )


def find_stretched_duration(
    before: float,
    after: float,
    before_duration: float,
    after_duration: float,
    acceleration_limit: float,
    stretch_before: bool,
) -> float:
    """Returns one duration multiplied by 1.01 until the acceleration fits
    (findT1 / findT2).

    Like MoveIt, the loop tests the acceleration before each multiplication,
    so the result overshoots by one factor.
    """
    while (
        abs(
            compute_finite_difference_acceleration(
                before, after, before_duration, after_duration
            )
        )
        > acceleration_limit
    ):
        if stretch_before:
            before_duration *= STRETCH_FACTOR
        else:
            after_duration *= STRETCH_FACTOR
    return before_duration if stretch_before else after_duration


def compute_waypoint_states(
    positions: NDArray[np.float64], durations: NDArray[np.float64]
) -> TimedWaypoints:
    """Returns the time, velocity, and acceleration of each waypoint
    (updateTrajectory).

    The velocity is the mean of the adjacent segment velocities. End points
    mirror their neighbor, so their velocity is zero.
    """
    padded = np.concatenate([positions[1:2], positions, positions[-2:-1]])
    padded_durations = np.concatenate([durations[:1], durations, durations[-1:]])
    before_durations = padded_durations[:-1, None]
    after_durations = padded_durations[1:, None]
    before_velocities = (padded[1:-1] - padded[:-2]) / before_durations
    after_velocities = (padded[2:] - padded[1:-1]) / after_durations
    return TimedWaypoints(
        times=np.concatenate([[0.0], np.cumsum(durations)]),
        positions=positions,
        velocities=0.5 * (before_velocities + after_velocities),
        accelerations=2.0
        * (after_velocities - before_velocities)
        / (before_durations + after_durations),
    )
