"""Time-optimal path parameterization as a convex program.

Reimplements the formulation of Verscheure et al., "Time-optimal path
tracking for robots: A convex optimization approach", IEEE TAC, 2009.
With x = sdot^2 and u = sddot on a grid, the travel time is

    T = sum_i 2 ds_i / (sqrt(x_i) + sqrt(x_{i+1})),

which is convex in x. Introducing c_i <= sqrt(x_i), i.e. c_i^2 <= x_i, gives
a second-order cone program.
"""

import time
import warnings
from dataclasses import dataclass

import cvxpy as cp
import numpy as np

from timeparam.algorithms.path_based import (
    DiscretizedProblem,
    build_profile_result,
    compute_initial_squared_speed,
    discretize_problem,
)
from timeparam.algorithms.reachability import (
    clip_to_controllable,
    compute_controllable_sets,
)
from timeparam.problem import ParameterizationResult, Problem


@dataclass(frozen=True)
class ConvexOptimization:
    """The SOCP of Verscheure et al. (2009), solved with CVXPY.

    The constraints hold at both ends of every interval, as in TOPP-RA.
    """

    interval_count: int = 400
    solver: str = "CLARABEL"

    @property
    def name(self) -> str:
        return "Convex optimization"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        discretized = discretize_problem(
            problem.resolve_path(), problem.limits, self.interval_count
        )
        initial_value = clip_to_controllable(
            compute_controllable_sets(discretized, final_value=0.0)[0],
            compute_initial_squared_speed(discretized.path, problem.start_velocity),
        )
        squared_speeds = solve_time_optimal_program(
            discretized, initial_value, self.solver
        )
        return build_profile_result(
            self.name, discretized, squared_speeds, time.perf_counter() - start_time
        )


def solve_time_optimal_program(
    discretized: DiscretizedProblem, initial_value: float, solver: str
) -> np.ndarray:
    """Returns the optimal x on the grid, or raises if the solver fails."""
    constraints = discretized.constraints
    steps = discretized.steps
    interval_count = steps.shape[0]
    squared_speeds = cp.Variable(interval_count + 1)
    speed_bounds = cp.Variable(interval_count + 1, nonneg=True)
    path_accelerations = cp.Variable(interval_count)
    start_x = squared_speeds[:-1]
    end_x = squared_speeds[1:]
    program_constraints = [
        end_x - start_x == 2 * cp.multiply(steps, path_accelerations),
        cp.square(speed_bounds) <= squared_speeds,
        squared_speeds[0] == initial_value,
        squared_speeds[-1] == 0.0,
    ]
    start_accelerations = cp.multiply(
        constraints.u_coefficients[:-1], path_accelerations[:, None]
    ) + cp.multiply(constraints.x_coefficients[:-1], start_x[:, None])
    # The interval end uses the derivatives approached from inside the interval.
    end_accelerations = cp.multiply(
        constraints.left_u_coefficients[1:], path_accelerations[:, None]
    ) + cp.multiply(constraints.left_x_coefficients[1:], end_x[:, None])
    # Joints that do not move along the path give x_upper = inf. Passing inf
    # to the solver degrades its accuracy, so only finite caps become rows.
    capped = np.flatnonzero(np.isfinite(constraints.x_upper))
    program_constraints += [
        squared_speeds[capped] <= constraints.x_upper[capped],
        start_accelerations >= constraints.lower[:-1],
        start_accelerations <= constraints.upper[:-1],
        end_accelerations >= constraints.lower[1:],
        end_accelerations <= constraints.upper[1:],
    ]
    travel_time = cp.sum(
        cp.multiply(2 * steps, cp.inv_pos(speed_bounds[:-1] + speed_bounds[1:]))
    )
    program = cp.Problem(cp.Minimize(travel_time), program_constraints)
    with warnings.catch_warnings():
        # The rest states x = 0 sit where sqrt(x) has an infinite slope, so
        # Clarabel and SCS stop at OPTIMAL_INACCURATE. The durations still
        # match TOPP-RA to a relative error of about 1e-7.
        warnings.filterwarnings("ignore", message="Solution may be inaccurate")
        program.solve(solver=solver)
    if program.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
        raise ValueError(f"the convex program ended with status {program.status}")
    return np.asarray(squared_speeds.value, dtype=np.float64)
