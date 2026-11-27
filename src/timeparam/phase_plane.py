"""The discretized phase plane shared by the path-based algorithms.

With x = sdot^2 and u = sddot, every kinematic constraint at a grid point is
linear in (u, x):

    lower <= a * u + b * x <= upper,    0 <= x <= x_upper.

For a fixed x, each row bounds u by an affine function of x. This module keeps
those bounds as "control lines" and answers the two questions every algorithm
asks: which u are allowed at a given x, and which x admit any u at all.
"""

from dataclasses import dataclass, replace

import numpy as np
from numpy.typing import NDArray

from timeparam.limits import KinematicLimits
from timeparam.path import GeometricPath

# Rows with |a| below this value do not bound u. They bound x directly.
COEFFICIENT_EPSILON = 1e-9
# Relative slack that absorbs floating-point error in feasibility tests.
FEASIBILITY_TOLERANCE = 1e-9


@dataclass(frozen=True)
class PathConstraints:
    """Linear constraints on (u, x) at every grid point.

    Arrays indexed by grid point have shape (len(grid), row_count). The
    `left_*` coefficients use the path derivatives approached from smaller s.
    They differ from the plain ones only where q'' jumps, such as at the end
    of a circular blend.
    """

    grid: NDArray[np.float64]
    u_coefficients: NDArray[np.float64]
    x_coefficients: NDArray[np.float64]
    left_u_coefficients: NDArray[np.float64]
    left_x_coefficients: NDArray[np.float64]
    lower: NDArray[np.float64]
    upper: NDArray[np.float64]
    x_upper: NDArray[np.float64]


@dataclass(frozen=True)
class ControlLines:
    """Bounds on u at one grid point as affine functions of x.

    u >= lower_offsets[k] + lower_slopes[k] * x for every k, and
    u <= upper_offsets[k] + upper_slopes[k] * x for every k. x must lie in
    [x_min, x_max].
    """

    lower_offsets: NDArray[np.float64]
    lower_slopes: NDArray[np.float64]
    upper_offsets: NDArray[np.float64]
    upper_slopes: NDArray[np.float64]
    x_min: float
    x_max: float


@dataclass(frozen=True)
class ControlBounds:
    """The admissible range of u for each x in a batch."""

    lower: NDArray[np.float64]
    upper: NDArray[np.float64]
    feasible: NDArray[np.bool_]


@dataclass(frozen=True)
class Interval:
    """A closed interval. The interval is empty when lower > upper."""

    lower: float
    upper: float

    @property
    def empty(self) -> bool:
        """Returns True when no value lies in the interval."""
        return self.lower > self.upper


# A blend arc at a sharp corner can be far shorter than a uniform interval.
# With only one or two intervals, the constant-sddot steps cannot follow the
# turning tangent, and integration drives sdot^2 below zero.
MIN_PIECE_INTERVAL_COUNT = 8


def build_path_grid(path: GeometricPath, interval_count: int) -> NDArray[np.float64]:
    """Returns a uniform grid on [0, length] merged with the path breakpoints.

    The breakpoints keep each grid interval inside one smooth piece of the
    path, so constraints evaluated at the interval start hold for the piece.
    A piece with fewer than `MIN_PIECE_INTERVAL_COUNT` uniform intervals gets
    that many of its own.
    """
    uniform = np.linspace(0.0, path.length, interval_count + 1)
    breakpoints = np.asarray(path.breakpoints, dtype=float)
    short_pieces = [
        np.linspace(start, end, MIN_PIECE_INTERVAL_COUNT + 1)
        for start, end in zip(breakpoints[:-1], breakpoints[1:], strict=True)
        if np.count_nonzero((uniform > start) & (uniform < end))
        < MIN_PIECE_INTERVAL_COUNT - 1
    ]
    merged = np.unique(np.concatenate([uniform, breakpoints, *short_pieces]))
    minimum_spacing = 1e-9 * max(path.length, 1.0)
    keep = np.concatenate([[True], np.diff(merged) > minimum_spacing])
    grid = merged[keep]
    grid[-1] = path.length
    return grid


def build_kinematic_constraints(
    path: GeometricPath, limits: KinematicLimits, grid: NDArray[np.float64]
) -> PathConstraints:
    """Returns joint velocity and acceleration limits as constraints on (u, x).

    qdd = q' u + q'' x gives the acceleration rows. |q'| sdot <= v_max gives
    x <= (v_max / |q'|)^2 for each joint.
    """
    first = path.evaluate(grid, 1)
    second = path.evaluate(grid, 2)
    # A point this far below a breakpoint belongs to the preceding segment.
    left_grid = np.maximum(grid - 1e-12 * max(path.length, 1.0), 0.0)
    acceleration_bounds = np.tile(limits.acceleration, (grid.shape[0], 1))
    with np.errstate(divide="ignore"):
        velocity_caps = (limits.velocity / np.abs(first)) ** 2
    return PathConstraints(
        grid=grid,
        u_coefficients=first,
        x_coefficients=second,
        left_u_coefficients=path.evaluate(left_grid, 1),
        left_x_coefficients=path.evaluate(left_grid, 2),
        lower=-acceleration_bounds,
        upper=acceleration_bounds,
        x_upper=np.min(velocity_caps, axis=1),
    )


def build_control_lines(constraints: PathConstraints, index: int) -> ControlLines:
    """Returns the bounds on u at grid point `index` as affine functions of x."""
    return convert_rows_to_lines(
        constraints.u_coefficients[index],
        constraints.x_coefficients[index],
        constraints.lower[index],
        constraints.upper[index],
        float(constraints.x_upper[index]),
    )


def build_interval_lines(constraints: PathConstraints, index: int) -> ControlLines:
    """Returns the bounds on the constant u of interval [index, index + 1].

    The rows hold at both ends of the interval: the "first-order
    interpolation" discretization of Pham and Pham (2018). At the far end,
    x_{i+1} = x + 2 step u turns a_{i+1} u + b_{i+1} x_{i+1} into
    (a_{i+1} + 2 step b_{i+1}) u + b_{i+1} x. Evaluating only the start
    (collocation) lets the acceleration overshoot by O(step) between points.
    The far end uses the left-side derivatives, which belong to this interval.
    """
    step = float(constraints.grid[index + 1] - constraints.grid[index])
    next_a = constraints.left_u_coefficients[index + 1]
    next_b = constraints.left_x_coefficients[index + 1]
    return convert_rows_to_lines(
        np.concatenate([constraints.u_coefficients[index], next_a + 2 * step * next_b]),
        np.concatenate([constraints.x_coefficients[index], next_b]),
        np.concatenate([constraints.lower[index], constraints.lower[index + 1]]),
        np.concatenate([constraints.upper[index], constraints.upper[index + 1]]),
        float(constraints.x_upper[index]),
    )


def convert_rows_to_lines(
    a: NDArray[np.float64],
    b: NDArray[np.float64],
    lower: NDArray[np.float64],
    upper: NDArray[np.float64],
    x_upper: float,
) -> ControlLines:
    """Returns the rows lower <= a u + b x <= upper as bounds on u."""
    positive = a > COEFFICIENT_EPSILON
    negative = a < -COEFFICIENT_EPSILON
    # Dividing a row by a < 0 swaps its lower and upper sides.
    lower_offsets = np.concatenate(
        [lower[positive] / a[positive], upper[negative] / a[negative]]
    )
    lower_slopes = np.concatenate(
        [-b[positive] / a[positive], -b[negative] / a[negative]]
    )
    upper_offsets = np.concatenate(
        [upper[positive] / a[positive], lower[negative] / a[negative]]
    )
    upper_slopes = np.concatenate(
        [-b[positive] / a[positive], -b[negative] / a[negative]]
    )
    x_range = compute_x_range_without_control(
        b[~(positive | negative)],
        lower[~(positive | negative)],
        upper[~(positive | negative)],
    )
    return ControlLines(
        lower_offsets=lower_offsets,
        lower_slopes=lower_slopes,
        upper_offsets=upper_offsets,
        upper_slopes=upper_slopes,
        x_min=x_range.lower,
        x_max=min(x_range.upper, x_upper),
    )


def compute_x_range_without_control(
    b: NDArray[np.float64], lower: NDArray[np.float64], upper: NDArray[np.float64]
) -> Interval:
    """Returns the x in [0, inf) that satisfy lower <= b x <= upper for all rows."""
    x_min = 0.0
    x_max = np.inf
    for coefficient, row_lower, row_upper in zip(b, lower, upper, strict=True):
        if coefficient > COEFFICIENT_EPSILON:
            x_min = max(x_min, row_lower / coefficient)
            x_max = min(x_max, row_upper / coefficient)
        elif coefficient < -COEFFICIENT_EPSILON:
            x_min = max(x_min, row_upper / coefficient)
            x_max = min(x_max, row_lower / coefficient)
        elif row_lower > 0.0 or row_upper < 0.0:
            return Interval(lower=np.inf, upper=-np.inf)
    return Interval(lower=float(x_min), upper=float(x_max))


def compute_control_bounds(
    lines: ControlLines, x: NDArray[np.float64]
) -> ControlBounds:
    """Returns the admissible u range for each value in `x`."""
    x_column = np.asarray(x, dtype=np.float64)[:, None]
    lower = np.max(
        lines.lower_offsets + lines.lower_slopes * x_column, axis=1, initial=-np.inf
    )
    upper = np.min(
        lines.upper_offsets + lines.upper_slopes * x_column, axis=1, initial=np.inf
    )
    slack = FEASIBILITY_TOLERANCE * (1.0 + np.abs(lower) + np.abs(upper))
    x_slack = FEASIBILITY_TOLERANCE * (1.0 + np.abs(x))
    feasible = (
        (lower <= upper + slack)
        & (x >= lines.x_min - x_slack)
        & (x <= lines.x_max + x_slack)
    )
    return ControlBounds(lower=lower, upper=upper, feasible=feasible)


def compute_feasible_interval(lines: ControlLines) -> Interval:
    """Returns the x that admit at least one u: an exact two-variable LP.

    Some u exists iff every lower line lies below every upper line. Each pair
    (k, l) gives one linear inequality in x, so the answer is an interval.
    """
    slope_gaps = lines.lower_slopes[:, None] - lines.upper_slopes[None, :]
    offset_gaps = lines.upper_offsets[None, :] - lines.lower_offsets[:, None]
    tolerance = FEASIBILITY_TOLERANCE * (1.0 + np.abs(offset_gaps))
    if np.any((np.abs(slope_gaps) <= COEFFICIENT_EPSILON) & (offset_gaps < -tolerance)):
        return Interval(lower=np.inf, upper=-np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        ratios = offset_gaps / slope_gaps
    upper_caps = ratios[slope_gaps > COEFFICIENT_EPSILON]
    lower_caps = ratios[slope_gaps < -COEFFICIENT_EPSILON]
    return Interval(
        lower=float(max(lines.x_min, np.max(lower_caps, initial=-np.inf))),
        upper=float(min(lines.x_max, np.min(upper_caps, initial=np.inf))),
    )


def add_target_interval(
    lines: ControlLines, step: float, target: Interval
) -> ControlLines:
    """Returns `lines` plus the rows that force x + 2 step u into `target`."""
    return replace(
        lines,
        lower_offsets=np.append(lines.lower_offsets, target.lower / (2 * step)),
        lower_slopes=np.append(lines.lower_slopes, -1.0 / (2 * step)),
        upper_offsets=np.append(lines.upper_offsets, target.upper / (2 * step)),
        upper_slopes=np.append(lines.upper_slopes, -1.0 / (2 * step)),
    )


def compute_maximum_velocity_curve(constraints: PathConstraints) -> NDArray[np.float64]:
    """Returns the MVC: the largest admissible x at each grid point.

    Returns -inf at grid points where even x = 0 is inadmissible.
    """
    curve = np.empty(constraints.grid.shape[0])
    for index in range(constraints.grid.shape[0]):
        interval = compute_feasible_interval(build_control_lines(constraints, index))
        curve[index] = -np.inf if interval.empty else interval.upper
    return curve
