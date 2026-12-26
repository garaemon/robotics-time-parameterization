"""ISP: Iterative Spline Parameterization from MoveIt (Ken Anderson, 2017).

A port of `iterative_spline_parameterization.cpp` (MoveIt 2, Humble branch):
https://github.com/moveit/moveit2/blob/humble/moveit_core/trajectory_processing/src/iterative_spline_parameterization.cpp

The method fits a clamped cubic spline in time through the waypoints and
stretches segment durations until the spline accelerations at the waypoints
are within limits. Between waypoints, the spline acceleration is linear, so
it stays within limits, but the velocity can peak above its limit.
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

# The stretch loop stops once sqrt(acceleration / limit) is at most this factor,
# so the acceleration may still be about 2% over its limit; the final uniform
# scaling removes that excess.
CONVERGENCE_FACTOR = 1.01
# Each stretch applies 1/16 of the factor that the acceleration asks for.
STRETCH_DAMPING = 16.0


@dataclass(frozen=True)
class SplineDerivatives:
    """Velocities and accelerations of a cubic spline at its knots."""

    velocities: NDArray[np.float64]
    accelerations: NDArray[np.float64]


@dataclass(frozen=True)
class IterativeSplineParameterization:
    """ISP with MoveIt's default `add_points=True`."""

    sample_count: int | None = 50
    add_points: bool = True

    @property
    def name(self) -> str:
        return "ISP"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        positions = sample_problem_waypoints(problem, self.sample_count)
        if self.add_points:
            positions = insert_end_neighbors(positions)
        if positions.shape[0] < 4:
            raise ValueError("ISP needs at least 4 waypoints")
        timed = compute_spline_timing(
            positions,
            problem.limits.velocity,
            problem.limits.acceleration,
            self.add_points,
            problem.start_velocity,
        )
        return build_waypoint_result(self.name, timed, time.perf_counter() - start_time)


def insert_end_neighbors(positions: NDArray[np.float64]) -> NDArray[np.float64]:
    """Returns the waypoints with a point 10% of the way into each end segment.

    The spline moves these two points later to force zero acceleration at the
    ends.
    """
    second = 0.9 * positions[0] + 0.1 * positions[1]
    second_last = 0.1 * positions[-2] + 0.9 * positions[-1]
    return np.vstack(
        [positions[:1], second, positions[1:-1], second_last, positions[-1:]]
    )


def compute_spline_timing(
    positions: NDArray[np.float64],
    velocity_limits: NDArray[np.float64],
    acceleration_limits: NDArray[np.float64],
    add_points: bool,
    start_velocities: NDArray[np.float64] | None = None,
) -> TimedWaypoints:
    """Returns the stretched timing and the final spline (computeTimeStamps).

    Like MoveIt, the spline starts with the velocity of the first waypoint.
    """
    if start_velocities is None:
        start_velocities = np.zeros(positions.shape[1])
    durations = (
        np.max(np.abs(np.diff(positions, axis=0)) / velocity_limits, axis=1)
        + np.finfo(float).eps
    )
    while True:
        joint_positions = [
            adjust_end_neighbors(
                positions[:, joint], durations, float(start_velocities[joint])
            )
            if add_points
            else positions[:, joint]
            for joint in range(positions.shape[1])
        ]
        stretch = compute_stretch_factors(
            joint_positions, durations, acceleration_limits, start_velocities
        )
        if stretch is None:
            break
        durations = durations * stretch
    adjusted = np.column_stack(joint_positions)
    return apply_global_adjustment(
        adjusted, durations, velocity_limits, acceleration_limits, start_velocities
    )


def compute_stretch_factors(
    joint_positions: list[NDArray[np.float64]],
    durations: NDArray[np.float64],
    acceleration_limits: NDArray[np.float64],
    start_velocities: NDArray[np.float64] | None = None,
) -> NDArray[np.float64] | None:
    """Returns the per-segment stretch, or None once all accelerations fit."""
    factors = np.ones(durations.shape[0])
    converged = True
    for joint, positions in enumerate(joint_positions):
        start_velocity = 0.0 if start_velocities is None else start_velocities[joint]
        spline = fit_clamped_cubic_spline(
            positions, durations, float(start_velocity), 0.0
        )
        excess = np.sqrt(
            np.maximum(np.abs(spline.accelerations) / acceleration_limits[joint], 1.0)
        )
        converged = converged and bool(np.all(excess <= CONVERGENCE_FACTOR))
        damped = (excess - 1.0) / STRETCH_DAMPING + 1.0
        # A knot's factor applies to both adjacent segments.
        factors = np.maximum(factors, np.maximum(damped[:-1], damped[1:]))
    return None if converged else factors


def apply_global_adjustment(
    positions: NDArray[np.float64],
    durations: NDArray[np.float64],
    velocity_limits: NDArray[np.float64],
    acceleration_limits: NDArray[np.float64],
    start_velocities: NDArray[np.float64] | None = None,
) -> TimedWaypoints:
    """Returns the timing scaled uniformly so that knot velocities and
    accelerations are within limits (globalAdjustment).

    The clamped end velocities do not scale with time, so they do not count
    toward the velocity ratio.
    """
    if start_velocities is None:
        start_velocities = np.zeros(positions.shape[1])
    splines = [
        fit_clamped_cubic_spline(
            positions[:, joint], durations, float(start_velocities[joint]), 0.0
        )
        for joint in range(positions.shape[1])
    ]
    velocity_ratio = max(
        float(np.max(np.abs(spline.velocities[1:-1]), initial=0.0))
        / velocity_limits[joint]
        for joint, spline in enumerate(splines)
    )
    acceleration_ratio = max(
        float(np.max(np.abs(spline.accelerations))) / acceleration_limits[joint]
        for joint, spline in enumerate(splines)
    )
    scale = max(1.0, velocity_ratio, np.sqrt(acceleration_ratio))
    scaled_durations = durations * scale
    final_splines = [
        fit_clamped_cubic_spline(
            positions[:, joint], scaled_durations, float(start_velocities[joint]), 0.0
        )
        for joint in range(positions.shape[1])
    ]
    return TimedWaypoints(
        times=np.concatenate([[0.0], np.cumsum(scaled_durations)]),
        positions=positions,
        velocities=np.column_stack([spline.velocities for spline in final_splines]),
        accelerations=np.column_stack(
            [spline.accelerations for spline in final_splines]
        ),
    )


def fit_clamped_cubic_spline(
    positions: NDArray[np.float64],
    durations: NDArray[np.float64],
    start_velocity: float,
    end_velocity: float,
) -> SplineDerivatives:
    """Returns knot velocities and accelerations of the clamped cubic spline.

    Solves MoveIt's tridiagonal system with the Thomas algorithm.
    """
    count = positions.shape[0]
    slopes = np.diff(positions) / durations
    sweep = np.empty(count)
    rhs = np.empty(count)
    sweep[0] = 0.5
    rhs[0] = 3.0 * (slopes[0] - start_velocity) / durations[0]
    for index in range(1, count - 1):
        span = durations[index - 1] + durations[index]
        weight = durations[index - 1] / span
        denominator = 2.0 - weight * sweep[index - 1]
        sweep[index] = (1.0 - weight) / denominator
        raw = 6.0 * (slopes[index] - slopes[index - 1]) / span
        rhs[index] = (raw - weight * rhs[index - 1]) / denominator
    last_denominator = durations[-1] * (2.0 - sweep[count - 2])
    rhs[-1] = (
        6.0 * (end_velocity - slopes[-1]) - durations[-1] * rhs[count - 2]
    ) / last_denominator
    accelerations = np.empty(count)
    accelerations[-1] = rhs[-1]
    for index in range(count - 2, -1, -1):
        accelerations[index] = rhs[index] - sweep[index] * accelerations[index + 1]
    velocities = np.empty(count)
    velocities[0] = start_velocity
    velocities[1:-1] = (
        slopes[1:]
        - (2.0 * accelerations[1:-1] + accelerations[2:]) * durations[1:] / 6.0
    )
    velocities[-1] = end_velocity
    return SplineDerivatives(velocities=velocities, accelerations=accelerations)


def adjust_end_neighbors(
    positions: NDArray[np.float64],
    durations: NDArray[np.float64],
    start_velocity: float = 0.0,
) -> NDArray[np.float64]:
    """Returns positions with the 2nd and 2nd-last points moved so that the
    spline acceleration is zero at both ends (adjust_two_positions).

    The end acceleration is affine in each moved point, so two trial fits
    determine the root.
    """
    low = positions.copy()
    low[1] = low[0]
    low[-2] = low[-3]
    low_spline = fit_clamped_cubic_spline(low, durations, start_velocity, 0.0)
    high = positions.copy()
    high[1] = high[2]
    high[-2] = high[-1]
    high_spline = fit_clamped_cubic_spline(high, durations, start_velocity, 0.0)
    adjusted = high.copy()
    start_gap = high_spline.accelerations[0] - low_spline.accelerations[0]
    end_gap = high_spline.accelerations[-1] - low_spline.accelerations[-1]
    if start_gap != 0.0:
        adjusted[1] = adjusted[0] + (adjusted[2] - adjusted[0]) / start_gap * (
            -low_spline.accelerations[0]
        )
    if end_gap != 0.0:
        adjusted[-2] = adjusted[-3] + (adjusted[-1] - adjusted[-3]) / end_gap * (
            -low_spline.accelerations[-1]
        )
    return adjusted
