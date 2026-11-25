"""TOTG: time-optimal trajectory generation for waypoint paths.

Reimplements the idea of Kunz and Stilman, "Time-optimal trajectory
generation for path following with bounded acceleration and velocity",
RSS, 2012, which is MoveIt 2's default time parameterization:

1. Replace each corner of the piecewise linear path with a circular blend
   that stays within `max_deviation` of the waypoint.
2. Run phase-plane integration on the resulting arc-length path.

The original integrates with exact switch-point search. This version reuses
the grid-based integration of `NumericalIntegration`, with grid points on
every line/arc boundary.
"""

import time
from dataclasses import dataclass

from timeparam.algorithms.numerical_integration import integrate_optimal_profile
from timeparam.algorithms.path_based import build_profile_result, discretize_problem
from timeparam.path import CircularBlendPath
from timeparam.problem import ParameterizationResult, Problem


@dataclass(frozen=True)
class TimeOptimalTrajectoryGeneration:
    """TOTG on the problem waypoints. Ignores `Problem.path`.

    `max_deviation` uses joint-space distance. MoveIt's default
    `path_tolerance` is 0.1.
    """

    max_deviation: float = 0.1
    interval_count: int = 400

    @property
    def name(self) -> str:
        return "TOTG"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        path = CircularBlendPath(problem.waypoints, self.max_deviation)
        discretized = discretize_problem(path, problem.limits, self.interval_count)
        squared_speeds = integrate_optimal_profile(discretized)
        return build_profile_result(
            self.name, discretized, squared_speeds, time.perf_counter() - start_time
        )
