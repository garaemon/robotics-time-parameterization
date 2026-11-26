"""TOPP-RA: time-optimal path parameterization by reachability analysis.

Reimplements Pham and Pham, "A new approach to time-optimal path
parameterization based on reachability analysis", IEEE T-RO, 2018.
"""

import time
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from timeparam.algorithms.path_based import (
    DiscretizedProblem,
    build_profile_result,
    compute_initial_squared_speed,
    discretize_problem,
)
from timeparam.phase_plane import (
    Interval,
    add_target_interval,
    build_interval_lines,
    compute_control_bounds,
    compute_feasible_interval,
)
from timeparam.problem import ParameterizationResult, Problem


@dataclass(frozen=True)
class ReachabilityAnalysis:
    """TOPP-RA on the problem path with `interval_count` grid intervals."""

    interval_count: int = 400

    @property
    def name(self) -> str:
        return "TOPP-RA"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        discretized = discretize_problem(
            problem.resolve_path(), problem.limits, self.interval_count
        )
        controllable_sets = compute_controllable_sets(discretized, final_value=0.0)
        initial_value = clip_to_controllable(
            controllable_sets[0],
            compute_initial_squared_speed(discretized.path, problem.start_velocity),
        )
        squared_speeds = select_greedy_profile(
            discretized, controllable_sets, initial_value
        )
        return build_profile_result(
            self.name, discretized, squared_speeds, time.perf_counter() - start_time
        )


def compute_controllable_sets(
    discretized: DiscretizedProblem, final_value: float
) -> list[Interval]:
    """Returns K_i: the x at grid point i from which the end state is reachable.

    The backward pass solves two LPs per stage: the lowest and the highest x
    for which some admissible u leads into K_{i+1}.
    """
    grid_size = discretized.grid.shape[0]
    sets = [Interval(lower=np.inf, upper=-np.inf)] * grid_size
    sets[-1] = Interval(lower=final_value, upper=final_value)
    for index in range(grid_size - 2, -1, -1):
        lines = add_target_interval(
            build_interval_lines(discretized.constraints, index),
            float(discretized.steps[index]),
            sets[index + 1],
        )
        interval = compute_feasible_interval(lines)
        if interval.empty:
            raise ValueError(f"no controllable state at grid point {index}")
        sets[index] = interval
    return sets


def clip_to_controllable(initial_set: Interval, initial_value: float) -> float:
    """Returns the controllable x closest to `initial_value`.

    A start faster than the path allows cannot stop in time, so the
    trajectory starts at the fastest controllable speed instead. The joint
    velocity then jumps at t = 0.
    """
    return float(np.clip(initial_value, initial_set.lower, initial_set.upper))


def select_greedy_profile(
    discretized: DiscretizedProblem,
    controllable_sets: list[Interval],
    initial_value: float,
) -> NDArray[np.float64]:
    """Returns x by choosing, at each stage, the largest u that stays controllable.

    The forward pass solves one LP per stage. The LP has one free variable
    here, so its solution is the upper end of an interval.
    """
    if not controllable_sets[0].lower <= initial_value <= controllable_sets[0].upper:
        raise ValueError("the initial state is not controllable")
    squared_speeds = np.empty(discretized.grid.shape[0])
    squared_speeds[0] = initial_value
    for index in range(discretized.grid.shape[0] - 1):
        step = float(discretized.steps[index])
        lines = add_target_interval(
            build_interval_lines(discretized.constraints, index),
            step,
            controllable_sets[index + 1],
        )
        bounds = compute_control_bounds(lines, squared_speeds[index : index + 1])
        next_value = squared_speeds[index] + 2.0 * step * bounds.upper[0]
        target = controllable_sets[index + 1]
        squared_speeds[index + 1] = np.clip(next_value, target.lower, target.upper)
    return squared_speeds
