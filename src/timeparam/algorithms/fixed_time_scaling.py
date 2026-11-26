"""Classical fixed-shape time scalings of the spline path.

These follow the textbook recipe (Lynch and Park, "Modern Robotics", 2017,
Section 9.2): the path position is s(t) = L sigma(t / T) for a fixed shape
sigma on [0, 1], and only the duration T is chosen. Velocity, acceleration,
and jerk scale as 1 / T, 1 / T^2, and 1 / T^3, so the smallest T that keeps
every sample within the limits has a closed form.

Two shapes are provided:

- The quintic 10 tau^3 - 15 tau^4 + 6 tau^5, which is the minimum-jerk motion
  of Flash and Hogan (1985) for a rest-to-rest move.
- The trapezoidal velocity profile (linear segment with parabolic blends).

Unlike TOPP, the shape cannot slow down only where the path is hard, so the
hardest point of the path sets the speed everywhere. Both start at rest.
"""

import time
from dataclasses import dataclass
from typing import ClassVar, Protocol

import numpy as np
from numpy.typing import ArrayLike, NDArray

from timeparam.algorithms.path_based import discretize_problem
from timeparam.limits import KinematicLimits
from timeparam.path import GeometricPath, SplinePath
from timeparam.problem import ParameterizationResult, Problem
from timeparam.trajectory import PhaseProfile, TrajectorySamples

# Bisection steps that invert sigma; 2^-60 is below double precision.
INVERSION_STEP_COUNT = 60
BLEND_CANDIDATES = np.linspace(0.02, 0.5, 25)
BLEND_REFINEMENT_COUNT = 17


class TimeScalingShape(Protocol):
    """A monotonic sigma(tau) on [0, 1] with sigma(0) = 0 and sigma(1) = 1."""

    # False when sigma'' jumps, which makes the jerk unbounded.
    has_bounded_jerk: ClassVar[bool]

    def evaluate(self, tau: NDArray[np.float64], order: int) -> NDArray[np.float64]:
        """Returns d^order sigma / dtau^order for order 0 to 3."""
        ...


@dataclass(frozen=True)
class QuinticShape:
    """The minimum-jerk rest-to-rest shape."""

    has_bounded_jerk: ClassVar[bool] = True

    def evaluate(self, tau: NDArray[np.float64], order: int) -> NDArray[np.float64]:
        if order == 0:
            return tau**3 * (10.0 + tau * (-15.0 + 6.0 * tau))
        if order == 1:
            return 30.0 * tau**2 * (1.0 + tau * (-2.0 + tau))
        if order == 2:
            return 60.0 * tau * (1.0 + tau * (-3.0 + 2.0 * tau))
        return 60.0 + tau * (-360.0 + 360.0 * tau)


@dataclass(frozen=True)
class TrapezoidalShape:
    """Constant acceleration for `blend_fraction` of the time, cruise, then mirror.

    `blend_fraction` lies in (0, 0.5]; 0.5 gives a triangular profile.
    """

    blend_fraction: float
    has_bounded_jerk: ClassVar[bool] = False

    def evaluate(self, tau: NDArray[np.float64], order: int) -> NDArray[np.float64]:
        blend = self.blend_fraction
        peak_speed = 1.0 / (1.0 - blend)
        acceleration = peak_speed / blend
        remaining = 1.0 - tau
        accelerating = tau < blend
        braking = tau > 1.0 - blend
        if order == 0:
            cruise = 0.5 * acceleration * blend**2 + peak_speed * (tau - blend)
            return np.where(
                accelerating,
                0.5 * acceleration * tau**2,
                np.where(braking, 1.0 - 0.5 * acceleration * remaining**2, cruise),
            )
        if order == 1:
            return np.where(
                accelerating,
                acceleration * tau,
                np.where(braking, acceleration * remaining, peak_speed),
            )
        if order == 2:
            return np.where(
                accelerating, acceleration, np.where(braking, -acceleration, 0.0)
            )
        return np.zeros_like(tau)


class FixedShapeTrajectory:
    """The trajectory q(L sigma(t / T)) along a path."""

    def __init__(
        self, path: GeometricPath, shape: TimeScalingShape, duration: float
    ) -> None:
        self._path = path
        self._shape = shape
        self._duration = duration

    @property
    def duration(self) -> float:
        return self._duration

    def sample(self, times: ArrayLike) -> TrajectorySamples:
        clipped_times = np.clip(
            np.atleast_1d(np.asarray(times, float)), 0.0, self._duration
        )
        tau = clipped_times / self._duration
        length = self._path.length
        path_positions = np.clip(length * self._shape.evaluate(tau, 0), 0.0, length)
        path_speeds = length * self._shape.evaluate(tau, 1) / self._duration
        path_accelerations = length * self._shape.evaluate(tau, 2) / self._duration**2
        first = self._path.evaluate(path_positions, 1)
        second = self._path.evaluate(path_positions, 2)
        return TrajectorySamples(
            times=clipped_times,
            positions=self._path.evaluate(path_positions, 0),
            velocities=first * path_speeds[:, None],
            accelerations=first * path_accelerations[:, None]
            + second * (path_speeds**2)[:, None],
        )


def compute_minimum_duration(
    path: GeometricPath,
    limits: KinematicLimits,
    shape: TimeScalingShape,
    sample_count: int,
) -> float:
    """Returns the smallest T that keeps every sampled joint within the limits.

    With T = 1, the joint velocity, acceleration, and jerk at each sample are
    the coefficients of 1 / T, 1 / T^2, and 1 / T^3. Jerk is checked only for
    shapes with bounded jerk, and only when `limits.jerk` is set.
    """
    length = path.length
    # On a cubic spline, |q''| peaks at the knots, which a uniform tau grid
    # steps over at high path speed.
    tau = np.union1d(
        np.linspace(0.0, 1.0, sample_count + 1),
        invert_shape(shape, path.breakpoints / length),
    )
    speed = (length * shape.evaluate(tau, 1))[:, None]
    acceleration = (length * shape.evaluate(tau, 2))[:, None]
    path_positions = np.clip(length * shape.evaluate(tau, 0), 0.0, length)
    first = path.evaluate(path_positions, 1)
    second = path.evaluate(path_positions, 2)
    velocity_bound = np.max(np.abs(first * speed) / limits.velocity)
    acceleration_bound = np.max(
        np.abs(second * speed**2 + first * acceleration) / limits.acceleration
    )
    bounds = [float(velocity_bound), float(np.sqrt(acceleration_bound))]
    if shape.has_bounded_jerk and limits.jerk is not None:
        jerk = (length * shape.evaluate(tau, 3))[:, None]
        third = path.evaluate(path_positions, 3)
        joint_jerks = (
            third * speed**3 + 3.0 * second * speed * acceleration + first * jerk
        )
        bounds.append(float(np.cbrt(np.max(np.abs(joint_jerks) / limits.jerk))))
    return max(bounds)


def invert_shape(
    shape: TimeScalingShape, fractions: NDArray[np.float64]
) -> NDArray[np.float64]:
    """Returns tau with sigma(tau) = fractions, for fractions in [0, 1]."""
    lower = np.zeros_like(fractions)
    upper = np.ones_like(fractions)
    for _ in range(INVERSION_STEP_COUNT):
        middle = 0.5 * (lower + upper)
        below = shape.evaluate(middle, 0) < fractions
        lower = np.where(below, middle, lower)
        upper = np.where(below, upper, middle)
    return 0.5 * (lower + upper)


def find_fastest_blend(
    path: GeometricPath, limits: KinematicLimits, sample_count: int
) -> float:
    """Returns the blend fraction with the shortest trapezoid.

    A coarse scan over (0, 0.5] picks the best candidate, then a finer scan
    around it refines the choice. Scans need no unimodality.
    """

    def find_best(candidates: NDArray[np.float64]) -> float:
        durations = [
            compute_minimum_duration(
                path, limits, TrapezoidalShape(float(blend)), sample_count
            )
            for blend in candidates
        ]
        return float(candidates[int(np.argmin(durations))])

    coarse = find_best(BLEND_CANDIDATES)
    spacing = float(BLEND_CANDIDATES[1] - BLEND_CANDIDATES[0])
    return find_best(
        np.linspace(
            max(coarse - spacing, 0.01),
            min(coarse + spacing, 0.5),
            BLEND_REFINEMENT_COUNT,
        )
    )


def build_fixed_shape_result(
    algorithm: str,
    problem: Problem,
    shape_for_path,
    interval_count: int,
    start_time: float,
) -> ParameterizationResult:
    """Returns the scaled trajectory with its phase profile on the TOPP grid."""
    path = SplinePath(problem.waypoints)
    shape: TimeScalingShape = shape_for_path(path)
    duration = compute_minimum_duration(path, problem.limits, shape, interval_count)
    discretized = discretize_problem(path, problem.limits, interval_count)
    tau = invert_shape(shape, discretized.grid / path.length)
    path_speeds = path.length * shape.evaluate(tau, 1) / duration
    profile = PhaseProfile(
        grid=discretized.grid,
        squared_speeds=path_speeds**2,
        maximum_velocity_curve=discretized.maximum_velocity_curve,
    )
    return ParameterizationResult(
        algorithm=algorithm,
        trajectory=FixedShapeTrajectory(path, shape, duration),
        computation_time=time.perf_counter() - start_time,
        path=path,
        phase_profile=profile,
    )


@dataclass(frozen=True)
class QuinticTimeScaling:
    """Minimum-jerk (quintic) time scaling. Ignores the initial state."""

    interval_count: int = 400

    @property
    def name(self) -> str:
        return "Quintic scaling"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        return build_fixed_shape_result(
            self.name,
            problem,
            lambda _path: QuinticShape(),
            self.interval_count,
            time.perf_counter(),
        )


@dataclass(frozen=True)
class TrapezoidalTimeScaling:
    """Trapezoidal velocity time scaling. Ignores the initial state.

    When `blend_fraction` is None, the fastest blend for the path is chosen.
    """

    blend_fraction: float | None = None
    interval_count: int = 400

    @property
    def name(self) -> str:
        return "Trapezoidal scaling"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        def choose_shape(path: GeometricPath) -> TrapezoidalShape:
            if self.blend_fraction is not None:
                return TrapezoidalShape(self.blend_fraction)
            return TrapezoidalShape(
                find_fastest_blend(path, problem.limits, self.interval_count)
            )

        return build_fixed_shape_result(
            self.name, problem, choose_shape, self.interval_count, time.perf_counter()
        )
