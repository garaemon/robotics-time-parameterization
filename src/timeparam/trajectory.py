"""Time-indexed trajectories returned by the algorithms."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import ArrayLike, NDArray

from timeparam.path import GeometricPath


@dataclass(frozen=True)
class TrajectorySamples:
    """Joint states at `times`. Each state array has shape (len(times), dof)."""

    times: NDArray[np.float64]
    positions: NDArray[np.float64]
    velocities: NDArray[np.float64]
    accelerations: NDArray[np.float64]


class Trajectory(Protocol):
    """A joint trajectory defined for t in [0, duration] seconds."""

    @property
    def duration(self) -> float: ...

    def sample(self, times: ArrayLike) -> TrajectorySamples:
        """Returns the joint states at `times`, clipped to [0, duration]."""
        ...


@dataclass(frozen=True)
class PhaseProfile:
    """A speed profile along a path, sampled on a grid of path positions.

    `squared_speeds[i]` is x = sdot^2 at `grid[i]`. The maximum velocity
    curve (MVC) is the largest admissible x at each grid point, when known.
    """

    grid: NDArray[np.float64]
    squared_speeds: NDArray[np.float64]
    maximum_velocity_curve: NDArray[np.float64] | None = None

    @property
    def speeds(self) -> NDArray[np.float64]:
        """Returns sdot at each grid point."""
        return np.sqrt(np.maximum(self.squared_speeds, 0.0))


def compute_knot_times(profile: PhaseProfile) -> NDArray[np.float64]:
    """Returns the time at each grid point when sddot is constant per interval.

    With constant sddot, the interval takes 2 ds / (sdot_i + sdot_{i+1}).
    """
    speeds = profile.speeds
    speed_sums = speeds[:-1] + speeds[1:]
    if np.any(speed_sums <= 0.0):
        raise ValueError("the profile stops inside the path")
    interval_durations = 2.0 * np.diff(profile.grid) / speed_sums
    return np.concatenate([[0.0], np.cumsum(interval_durations)])


class PhaseProfileTrajectory:
    """The trajectory q(s(t)) for a path and a speed profile along it."""

    def __init__(self, path: GeometricPath, profile: PhaseProfile) -> None:
        self._path = path
        self._profile = profile
        self._knot_times = compute_knot_times(profile)
        self._path_accelerations = np.diff(profile.squared_speeds) / (
            2.0 * np.diff(profile.grid)
        )

    @property
    def duration(self) -> float:
        return float(self._knot_times[-1])

    def sample(self, times: ArrayLike) -> TrajectorySamples:
        clipped_times = np.clip(np.atleast_1d(np.asarray(times, float)), 0, None)
        clipped_times = np.minimum(clipped_times, self.duration)
        interval_indices = np.clip(
            np.searchsorted(self._knot_times, clipped_times, side="right") - 1,
            0,
            len(self._path_accelerations) - 1,
        )
        elapsed = clipped_times - self._knot_times[interval_indices]
        start_speeds = self._profile.speeds[interval_indices]
        path_accelerations = self._path_accelerations[interval_indices]
        path_positions = np.minimum(
            self._profile.grid[interval_indices]
            + start_speeds * elapsed
            + 0.5 * path_accelerations * elapsed**2,
            self._profile.grid[interval_indices + 1],
        )
        path_speeds = np.maximum(start_speeds + path_accelerations * elapsed, 0.0)
        first = self._path.evaluate(path_positions, 1)
        second = self._path.evaluate(path_positions, 2)
        return TrajectorySamples(
            times=clipped_times,
            positions=self._path.evaluate(path_positions, 0),
            velocities=first * path_speeds[:, None],
            accelerations=first * path_accelerations[:, None]
            + second * (path_speeds**2)[:, None],
        )


class QuinticWaypointTrajectory:
    """Quintic Hermite interpolation of timed waypoints with velocities and
    accelerations.

    ROS joint trajectory controllers interpolate MoveIt output the same way
    when positions, velocities, and accelerations are all given.
    """

    def __init__(
        self,
        times: NDArray[np.float64],
        positions: NDArray[np.float64],
        velocities: NDArray[np.float64],
        accelerations: NDArray[np.float64],
    ) -> None:
        self._times = np.asarray(times, dtype=np.float64)
        self._positions = positions
        self._velocities = velocities
        self._accelerations = accelerations

    @property
    def duration(self) -> float:
        return float(self._times[-1])

    @property
    def waypoint_times(self) -> NDArray[np.float64]:
        """Returns the time stamp of each waypoint."""
        return self._times.copy()

    def sample(self, times: ArrayLike) -> TrajectorySamples:
        clipped_times = np.clip(np.atleast_1d(np.asarray(times, float)), 0, None)
        clipped_times = np.minimum(clipped_times, self.duration)
        indices = np.clip(
            np.searchsorted(self._times, clipped_times, side="right") - 1,
            0,
            len(self._times) - 2,
        )
        widths = (self._times[indices + 1] - self._times[indices])[:, None]
        coefficients = compute_quintic_coefficients(
            widths,
            self._positions[indices],
            self._velocities[indices],
            self._accelerations[indices],
            self._positions[indices + 1],
            self._velocities[indices + 1],
            self._accelerations[indices + 1],
        )
        elapsed = (clipped_times - self._times[indices])[:, None]
        powers = [elapsed**power for power in range(6)]
        return TrajectorySamples(
            times=clipped_times,
            positions=np.sum([coefficients[k] * powers[k] for k in range(6)], axis=0),
            velocities=np.sum(
                [k * coefficients[k] * powers[k - 1] for k in range(1, 6)], axis=0
            ),
            accelerations=np.sum(
                [k * (k - 1) * coefficients[k] * powers[k - 2] for k in range(2, 6)],
                axis=0,
            ),
        )


def compute_quintic_coefficients(
    width: NDArray,
    start_position: NDArray,
    start_velocity: NDArray,
    start_acceleration: NDArray,
    end_position: NDArray,
    end_velocity: NDArray,
    end_acceleration: NDArray,
) -> list[NDArray]:
    """Returns c0..c5 of the quintic matching both boundary states over `width`."""
    position_gap = end_position - start_position
    c3 = (
        20 * position_gap
        - (8 * end_velocity + 12 * start_velocity) * width
        - (3 * start_acceleration - end_acceleration) * width**2
    ) / (2 * width**3)
    c4 = (
        -30 * position_gap
        + (14 * end_velocity + 16 * start_velocity) * width
        + (3 * start_acceleration - 2 * end_acceleration) * width**2
    ) / (2 * width**4)
    c5 = (
        12 * position_gap
        - 6 * (end_velocity + start_velocity) * width
        + (end_acceleration - start_acceleration) * width**2
    ) / (2 * width**5)
    return [
        start_position,
        start_velocity,
        0.5 * start_acceleration,
        c3,
        c4,
        c5,
    ]
