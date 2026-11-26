"""Geometric paths q(s) that the path-based algorithms parameterize in time."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import ArrayLike, NDArray
from scipy.interpolate import CubicSpline

# Below this length or angle, a segment or a corner is treated as degenerate.
GEOMETRY_EPSILON = 1e-9


class GeometricPath(Protocol):
    """A curve q(s) in joint space for s in [0, length]."""

    @property
    def dof(self) -> int: ...

    @property
    def length(self) -> float: ...

    @property
    def breakpoints(self) -> NDArray[np.float64]:
        """Returns sorted s values, including 0 and length, where q'' may jump."""
        ...

    def evaluate(self, s: ArrayLike, order: int = 0) -> NDArray[np.float64]:
        """Returns d^order q / ds^order with shape (len(s), dof)."""
        ...


def convert_to_waypoint_array(waypoints: ArrayLike) -> NDArray[np.float64]:
    """Returns waypoints as a (count, dof) array, or raises for fewer than 2."""
    array = np.asarray(waypoints, dtype=np.float64)
    if array.ndim != 2 or array.shape[0] < 2:
        raise ValueError("waypoints must have shape (count >= 2, dof)")
    return array


class SplinePath:
    """A natural cubic spline through the waypoints.

    The spline uses cumulative chord length as its parameter, so s has the
    unit of joint-space distance but is not exactly the arc length. When
    `start_tangent` is given, q'(0) equals it instead of q''(0) being zero.
    """

    def __init__(
        self, waypoints: ArrayLike, start_tangent: ArrayLike | None = None
    ) -> None:
        self._waypoints = convert_to_waypoint_array(waypoints)
        chord_lengths = np.linalg.norm(np.diff(self._waypoints, axis=0), axis=1)
        if np.any(chord_lengths < GEOMETRY_EPSILON):
            raise ValueError("consecutive waypoints must be distinct")
        self._knots = np.concatenate([[0.0], np.cumsum(chord_lengths)])
        dof = self._waypoints.shape[1]
        start_condition = (
            (2, np.zeros(dof))
            if start_tangent is None
            else (1, np.asarray(start_tangent, dtype=np.float64))
        )
        self._spline = CubicSpline(
            self._knots,
            self._waypoints,
            # scipy accepts (order, value) pairs, but its stubs declare str.
            bc_type=(start_condition, (2, np.zeros(dof))),  # pyright: ignore[reportArgumentType]
        )

    @property
    def dof(self) -> int:
        return int(self._waypoints.shape[1])

    @property
    def length(self) -> float:
        return float(self._knots[-1])

    @property
    def breakpoints(self) -> NDArray[np.float64]:
        return self._knots.copy()

    def evaluate(self, s: ArrayLike, order: int = 0) -> NDArray[np.float64]:
        s_values = np.atleast_1d(np.asarray(s, dtype=np.float64))
        return np.asarray(self._spline(s_values, order), dtype=np.float64)


@dataclass(frozen=True)
class LinearSegment:
    """A straight segment from `start` along unit vector `direction`."""

    start: NDArray[np.float64]
    direction: NDArray[np.float64]
    length: float

    def evaluate(self, local_s: NDArray[np.float64], order: int) -> NDArray:
        if order == 0:
            return self.start + local_s[:, None] * self.direction
        if order == 1:
            return np.tile(self.direction, (local_s.shape[0], 1))
        return np.zeros((local_s.shape[0], self.start.shape[0]))


@dataclass(frozen=True)
class ArcSegment:
    """A circular arc: center + radius * (x cos(phi) + y sin(phi)).

    `x_axis` and `y_axis` are orthonormal. phi = local_s / radius, so the arc
    has unit speed.
    """

    center: NDArray[np.float64]
    x_axis: NDArray[np.float64]
    y_axis: NDArray[np.float64]
    radius: float
    length: float

    def evaluate(self, local_s: NDArray[np.float64], order: int) -> NDArray:
        angles = local_s[:, None] / self.radius
        cosines = np.cos(angles)
        sines = np.sin(angles)
        if order == 0:
            return self.center + self.radius * (
                cosines * self.x_axis + sines * self.y_axis
            )
        if order == 1:
            return -sines * self.x_axis + cosines * self.y_axis
        if order == 2:
            return -(cosines * self.x_axis + sines * self.y_axis) / self.radius
        return (sines * self.x_axis - cosines * self.y_axis) / self.radius**2


def build_corner_arc(
    start: NDArray[np.float64],
    corner: NDArray[np.float64],
    end: NDArray[np.float64],
    max_deviation: float,
) -> ArcSegment | None:
    """Returns the blend arc of Kunz and Stilman (2012) for one corner.

    `start` and `end` are the midpoints of the adjacent segments, as in
    MoveIt's TOTG. Returns None for a corner that needs no blend.
    """
    start_direction = (corner - start) / np.linalg.norm(corner - start)
    end_direction = (end - corner) / np.linalg.norm(end - corner)
    cosine = float(np.clip(start_direction @ end_direction, -1.0, 1.0))
    if cosine > 1.0 - GEOMETRY_EPSILON:
        return None
    if cosine < -1.0 + GEOMETRY_EPSILON:
        raise ValueError("a 180 degree turn cannot be blended")
    angle = np.arccos(cosine)
    distance = min(
        float(np.linalg.norm(start - corner)),
        float(np.linalg.norm(end - corner)),
        max_deviation * np.sin(0.5 * angle) / (1.0 - np.cos(0.5 * angle)),
    )
    radius = distance / np.tan(0.5 * angle)
    bisector = (end_direction - start_direction) / np.linalg.norm(
        end_direction - start_direction
    )
    center = corner + bisector * radius / np.cos(0.5 * angle)
    arc_start = corner - distance * start_direction
    x_axis = (arc_start - center) / np.linalg.norm(arc_start - center)
    return ArcSegment(
        center=center,
        x_axis=x_axis,
        y_axis=start_direction,
        radius=float(radius),
        length=float(angle * radius),
    )


def build_linear_segment(
    start: NDArray[np.float64], end: NDArray[np.float64]
) -> LinearSegment | None:
    """Returns the straight segment from start to end, or None if they coincide."""
    length = float(np.linalg.norm(end - start))
    if length < GEOMETRY_EPSILON:
        return None
    return LinearSegment(start=start, direction=(end - start) / length, length=length)


class CircularBlendPath:
    """Straight segments joined by circular blends, as in TOTG.

    Each blend stays within `max_deviation` of its corner waypoint. The path
    is parameterized by arc length.
    """

    def __init__(self, waypoints: ArrayLike, max_deviation: float) -> None:
        if max_deviation <= 0.0:
            raise ValueError("max_deviation must be positive")
        points = convert_to_waypoint_array(waypoints)
        self._dof = int(points.shape[1])
        self._segments = build_blended_segments(points, max_deviation)
        segment_lengths = [segment.length for segment in self._segments]
        self._segment_starts = np.concatenate([[0.0], np.cumsum(segment_lengths)])

    @property
    def dof(self) -> int:
        return self._dof

    @property
    def length(self) -> float:
        return float(self._segment_starts[-1])

    @property
    def breakpoints(self) -> NDArray[np.float64]:
        return self._segment_starts.copy()

    def evaluate(self, s: ArrayLike, order: int = 0) -> NDArray[np.float64]:
        s_values = np.clip(np.atleast_1d(np.asarray(s, dtype=np.float64)), 0, None)
        # side="right" assigns a boundary point to the segment that starts there.
        segment_indices = np.clip(
            np.searchsorted(self._segment_starts, s_values, side="right") - 1,
            0,
            len(self._segments) - 1,
        )
        result = np.empty((s_values.shape[0], self._dof))
        for index in np.unique(segment_indices):
            mask = segment_indices == index
            local_s = s_values[mask] - self._segment_starts[index]
            result[mask] = self._segments[index].evaluate(local_s, order)
        return result


def build_blended_segments(
    points: NDArray[np.float64], max_deviation: float
) -> list[LinearSegment | ArcSegment]:
    """Returns the alternating line and arc segments for the waypoints."""
    segments: list[LinearSegment | ArcSegment] = []
    current_start = points[0]
    for index in range(1, points.shape[0] - 1):
        arc = build_corner_arc(
            0.5 * (points[index - 1] + points[index]),
            points[index],
            0.5 * (points[index] + points[index + 1]),
            max_deviation,
        )
        if arc is None:
            continue
        arc_start = arc.evaluate(np.array([0.0]), 0)[0]
        line = build_linear_segment(current_start, arc_start)
        if line is not None:
            segments.append(line)
        segments.append(arc)
        current_start = arc.evaluate(np.array([arc.length]), 0)[0]
    final_line = build_linear_segment(current_start, points[-1])
    if final_line is not None:
        segments.append(final_line)
    if not segments:
        raise ValueError("the path has zero length")
    return segments
