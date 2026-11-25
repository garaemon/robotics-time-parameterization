"""Checks ISP's spline code against lean/TimeParam/TimeScaling.lean."""

import numpy as np
import pytest

from timeparam.algorithms.isp import apply_global_adjustment, fit_clamped_cubic_spline

POSITIONS = np.array([0.0, 1.0, 1.5, 0.5, 0.0])
DURATIONS = np.array([0.4, 0.7, 0.5, 0.6])


@pytest.mark.parametrize("scale", [0.5, 2.0, 3.7])
def test_refitting_scaled_durations_should_scale_knot_derivatives(scale):
    original = fit_clamped_cubic_spline(POSITIONS, DURATIONS, 0.0, 0.0)
    scaled = fit_clamped_cubic_spline(POSITIONS, scale * DURATIONS, 0.0, 0.0)

    np.testing.assert_allclose(
        np.concatenate([scaled.velocities, scaled.accelerations]),
        np.concatenate(
            [original.velocities / scale, original.accelerations / scale**2]
        ),
        atol=1e-12,
    )


def test_global_adjustment_should_bring_knots_within_limits():
    velocity_limits = np.array([0.5])
    acceleration_limits = np.array([1.0])

    timed = apply_global_adjustment(
        POSITIONS[:, None], DURATIONS, velocity_limits, acceleration_limits
    )
    spline = fit_clamped_cubic_spline(POSITIONS, np.diff(timed.times), 0.0, 0.0)

    assert np.max(np.abs(spline.velocities)) <= velocity_limits[0] + 1e-12
    assert np.max(np.abs(spline.accelerations)) <= acceleration_limits[0] + 1e-12


def test_thomas_solution_should_satisfy_tridiagonal_system():
    # lean/TimeParam/SplineSystem.lean: mu a_{i-1} + 2 a_i + lambda a_{i+1} = r_i.
    spline = fit_clamped_cubic_spline(POSITIONS, DURATIONS, 0.0, 0.0)
    accelerations = spline.accelerations
    slopes = np.diff(POSITIONS) / DURATIONS
    spans = DURATIONS[:-1] + DURATIONS[1:]
    lower = DURATIONS[:-1] / spans

    interior = (
        lower * accelerations[:-2]
        + 2 * accelerations[1:-1]
        + (1 - lower) * accelerations[2:]
    )
    rows = np.concatenate(
        [
            [2 * accelerations[0] + accelerations[1]],
            interior,
            [accelerations[-2] + 2 * accelerations[-1]],
        ]
    )
    rhs = np.concatenate(
        [
            [6 * slopes[0] / DURATIONS[0]],
            6 * np.diff(slopes) / spans,
            [-6 * slopes[-1] / DURATIONS[-1]],
        ]
    )

    np.testing.assert_allclose(rows, rhs, atol=1e-10)
