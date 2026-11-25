"""Checks `build_corner_arc` against the theorems of lean/TimeParam/TotgBlend.lean."""

from dataclasses import dataclass

import numpy as np
import pytest

from timeparam.path import ArcSegment, build_corner_arc

MAX_DEVIATION = 0.1


@dataclass(frozen=True)
class Corner:
    start: np.ndarray
    corner: np.ndarray
    end: np.ndarray

    @property
    def incoming(self) -> np.ndarray:
        return (self.corner - self.start) / np.linalg.norm(self.corner - self.start)

    @property
    def outgoing(self) -> np.ndarray:
        return (self.end - self.corner) / np.linalg.norm(self.end - self.corner)

    @property
    def half_angle(self) -> float:
        return 0.5 * float(np.arccos(np.clip(self.incoming @ self.outgoing, -1, 1)))


CORNERS = [
    Corner(np.array([0.0, 0.0]), np.array([1.0, 0.0]), np.array([1.0, 1.0])),
    Corner(
        np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.5, -0.5]), np.array([0.2, 1.5, 0.0])
    ),
    Corner(np.array([0.0, 0.0]), np.array([1.0, 0.0]), np.array([2.0, 0.05])),
]


def build_arc(corner: Corner) -> ArcSegment:
    arc = build_corner_arc(corner.start, corner.corner, corner.end, MAX_DEVIATION)
    assert arc is not None
    return arc


def compute_blend_distance(corner: Corner, arc: ArcSegment) -> float:
    return arc.radius * np.tan(corner.half_angle)


@pytest.mark.parametrize("corner", CORNERS)
def test_arc_should_end_tangent_to_outgoing_segment(corner):
    arc = build_arc(corner)
    distance = compute_blend_distance(corner, arc)
    end = arc.evaluate(np.array([arc.length]), order=0)[0]
    tangent = arc.evaluate(np.array([arc.length]), order=1)[0]

    np.testing.assert_allclose(
        np.concatenate([end, tangent]),
        np.concatenate([corner.corner + distance * corner.outgoing, corner.outgoing]),
        atol=1e-9,
    )


@pytest.mark.parametrize("corner", CORNERS)
def test_arc_midpoint_should_sit_at_proved_deviation(corner):
    arc = build_arc(corner)
    distance = compute_blend_distance(corner, arc)
    middle = arc.evaluate(np.array([0.5 * arc.length]), order=0)[0]
    expected = distance * (1 - np.cos(corner.half_angle)) / np.sin(corner.half_angle)

    assert np.linalg.norm(middle - corner.corner) == pytest.approx(expected)


@pytest.mark.parametrize("corner", CORNERS)
def test_arc_should_not_come_closer_than_midpoint(corner):
    arc = build_arc(corner)
    samples = arc.evaluate(np.linspace(0.0, arc.length, 1001), order=0)
    middle = arc.evaluate(np.array([0.5 * arc.length]), order=0)[0]

    distances = np.linalg.norm(samples - corner.corner, axis=1)
    assert distances.min() >= np.linalg.norm(middle - corner.corner) - 1e-12
