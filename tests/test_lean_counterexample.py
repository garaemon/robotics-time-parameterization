"""Ties the Lean proof in lean/TimeParam/QuinticOvershoot.lean to the quintic
interpolation that the Python library applies between waypoints."""

import numpy as np
import pytest
from numpy.polynomial import Polynomial

from timeparam.trajectory import compute_quintic_coefficients

LEAN_COEFFICIENTS = [0.0, 0.0, 0.0, 5 / 4, -15 / 16, 3 / 16]


def build_rest_to_rest_quintic() -> Polynomial:
    zero = np.zeros(1)
    coefficients = compute_quintic_coefficients(
        width=np.full(1, 2.0),
        start_position=zero,
        start_velocity=zero,
        start_acceleration=zero,
        end_position=np.ones(1),
        end_velocity=zero,
        end_acceleration=zero,
    )
    return Polynomial([float(coefficient[0]) for coefficient in coefficients])


def test_python_quintic_should_match_lean_counterexample():
    quintic = build_rest_to_rest_quintic()

    np.testing.assert_allclose(quintic.coef, LEAN_COEFFICIENTS, atol=1e-12)


def test_python_quintic_should_reach_proved_acceleration():
    quintic = build_rest_to_rest_quintic()

    assert quintic.deriv(2)(2 / 5) == pytest.approx(36 / 25)
