"""Numerical integration (NI) in the phase plane.

Follows the classical construction of Bobrow et al. (1985) and Shin and McKay
(1985): integrate maximum acceleration forward and maximum deceleration
backward, starting from the boundary states and from switch points on the
maximum velocity curve (MVC). The optimal profile is the lower envelope of
those curves.

Real NI codes locate switch points analytically and treat dynamic
singularities specially (Pham, 2014). This educational version instead starts
curves from every grid point on the MVC, so the true switch points are
always among the starts. In continuous time each extra curve bounds every
feasible profile from above and leaves the envelope unchanged. On the grid
that can fail: where the maximum acceleration falls steeply as x grows, a
curve that starts higher can land lower one step later, and the envelope
then dips slightly below the TOPP-RA profile.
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
    COEFFICIENT_EPSILON,
    ControlLines,
    build_control_lines,
    build_interval_lines,
    compute_control_bounds,
    compute_feasible_interval,
)
from timeparam.problem import ParameterizationResult, Problem

# Relative slack when testing whether a curve has crossed the MVC.
MVC_TOLERANCE = 1e-7


@dataclass(frozen=True)
class NumericalIntegration:
    """Phase-plane integration on the problem path."""

    interval_count: int = 400

    @property
    def name(self) -> str:
        return "Numerical integration"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        discretized = discretize_problem(
            problem.resolve_path(), problem.limits, self.interval_count
        )
        initial_value = compute_initial_squared_speed(
            discretized.path, problem.start_velocity
        )
        squared_speeds = integrate_optimal_profile(discretized, initial_value)
        return build_profile_result(
            self.name, discretized, squared_speeds, time.perf_counter() - start_time
        )


def integrate_optimal_profile(
    discretized: DiscretizedProblem, initial_value: float = 0.0
) -> NDArray[np.float64]:
    """Returns the lower envelope of all acceleration and deceleration curves.

    The forward curve from s = 0 starts at `initial_value`, capped by the
    MVC. A start too fast to stop in time is cut down by the backward curves.
    """
    grid_size = discretized.grid.shape[0]
    interval_lines = [
        build_interval_lines(discretized.constraints, index)
        for index in range(grid_size - 1)
    ]
    ceiling = compute_interval_mvc(discretized, interval_lines)
    on_curve = np.flatnonzero(np.isfinite(ceiling) & (ceiling > 0.0))
    forward_curves = integrate_forward(
        discretized,
        interval_lines,
        ceiling,
        start_indices=np.concatenate([[0], on_curve]),
        start_values=np.concatenate(
            [[min(initial_value, max(ceiling[0], 0.0))], ceiling[on_curve]]
        ),
    )
    backward_curves = integrate_backward(
        discretized,
        interval_lines,
        ceiling,
        start_indices=np.concatenate([[grid_size - 1], on_curve]),
        start_values=np.concatenate([[0.0], ceiling[on_curve]]),
    )
    envelope = np.minimum(
        np.min(forward_curves, axis=0), np.min(backward_curves, axis=0)
    )
    envelope = np.minimum(envelope, ceiling)
    if not np.all(np.isfinite(envelope)):
        raise ValueError("no acceleration or deceleration curve covers the path")
    return envelope


def compute_interval_mvc(
    discretized: DiscretizedProblem, interval_lines: list[ControlLines]
) -> NDArray[np.float64]:
    """Returns the largest x at each grid point that admits a u for the
    interval that starts there. The last point uses its own constraints."""
    last_lines = build_control_lines(
        discretized.constraints, discretized.grid.shape[0] - 1
    )
    curve = []
    for lines in [*interval_lines, last_lines]:
        interval = compute_feasible_interval(lines)
        curve.append(-np.inf if interval.empty else interval.upper)
    return np.array(curve)


def integrate_forward(
    discretized: DiscretizedProblem,
    interval_lines: list[ControlLines],
    ceiling: NDArray[np.float64],
    start_indices: NDArray[np.int_],
    start_values: NDArray[np.float64],
) -> NDArray[np.float64]:
    """Returns maximum-acceleration curves, one row per start, inf where
    undefined. A curve ends where it crosses the MVC."""
    curves = np.full((start_indices.shape[0], discretized.grid.shape[0]), np.inf)
    curves[np.arange(start_indices.shape[0]), start_indices] = start_values
    for index in range(discretized.grid.shape[0] - 1):
        active = np.flatnonzero(
            (start_indices <= index) & np.isfinite(curves[:, index])
        )
        if active.size == 0:
            continue
        current = curves[active, index]
        bounds = compute_control_bounds(interval_lines[index], current)
        next_values = current + 2.0 * discretized.steps[index] * bounds.upper
        crossed = ~bounds.feasible | exceeds_ceiling(next_values, ceiling[index + 1])
        curves[active, index + 1] = np.where(crossed, np.inf, next_values)
    return curves


def integrate_backward(
    discretized: DiscretizedProblem,
    interval_lines: list[ControlLines],
    ceiling: NDArray[np.float64],
    start_indices: NDArray[np.int_],
    start_values: NDArray[np.float64],
) -> NDArray[np.float64]:
    """Returns maximum-deceleration curves integrated toward s = 0."""
    curves = np.full((start_indices.shape[0], discretized.grid.shape[0]), np.inf)
    curves[np.arange(start_indices.shape[0]), start_indices] = start_values
    for index in range(discretized.grid.shape[0] - 2, -1, -1):
        active = np.flatnonzero(
            (start_indices > index) & np.isfinite(curves[:, index + 1])
        )
        if active.size == 0:
            continue
        previous_values = compute_largest_predecessors(
            interval_lines[index],
            float(discretized.steps[index]),
            curves[active, index + 1],
        )
        crossed = ~np.isfinite(previous_values) | exceeds_ceiling(
            previous_values, ceiling[index]
        )
        curves[active, index] = np.where(crossed, np.inf, previous_values)
    return curves


def exceeds_ceiling(values: NDArray[np.float64], ceiling: float) -> NDArray[np.bool_]:
    """Returns True where a value lies above the MVC beyond the tolerance."""
    return values > ceiling + MVC_TOLERANCE * (1.0 + abs(ceiling))


def compute_largest_predecessors(
    lines: ControlLines, step: float, next_values: NDArray[np.float64]
) -> NDArray[np.float64]:
    """Returns the largest x_i that reaches each x_{i+1} with an admissible u.

    Substituting u = (x_{i+1} - x_i) / (2 step) turns every line into a bound
    on x_i alone, so the step is exact rather than explicit Euler. Returns
    inf where no x_i works.
    """
    inverse = 1.0 / (2.0 * step)
    targets = next_values[:, None] * inverse
    # u >= offset + slope x  ->  (slope + inverse) x <= targets - offset.
    lower_coefficients = lines.lower_slopes + inverse
    lower_rhs = targets - lines.lower_offsets
    # u <= offset + slope x  ->  (slope + inverse) x >= targets - offset.
    upper_coefficients = lines.upper_slopes + inverse
    upper_rhs = targets - lines.upper_offsets
    coefficients = np.concatenate([lower_coefficients, -upper_coefficients])
    rhs = np.concatenate([lower_rhs, -upper_rhs], axis=1)
    positive = coefficients > COEFFICIENT_EPSILON
    negative = coefficients < -COEFFICIENT_EPSILON
    upper_bound = np.min(
        rhs[:, positive] / coefficients[positive], axis=1, initial=np.inf
    )
    lower_bound = np.max(
        rhs[:, negative] / coefficients[negative], axis=1, initial=-np.inf
    )
    upper_bound = np.minimum(upper_bound, lines.x_max)
    lower_bound = np.maximum(lower_bound, lines.x_min)
    tolerance = MVC_TOLERANCE * (1.0 + np.abs(upper_bound))
    return np.where(lower_bound <= upper_bound + tolerance, upper_bound, np.inf)
