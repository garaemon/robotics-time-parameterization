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
