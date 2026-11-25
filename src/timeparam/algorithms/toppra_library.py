"""The official `toppra` library behind the common API.

The wrapper runs toppra on the same path and grid as `ReachabilityAnalysis`,
so the two results can be compared directly. Requires the `external` extra.
"""

import logging
import time
import warnings
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from timeparam.algorithms.path_based import build_profile_result, discretize_problem
from timeparam.path import GeometricPath
from timeparam.problem import ParameterizationResult, Problem


@dataclass(frozen=True)
class ToppraLibrary:
    """TOPP-RA from the `toppra` package with interpolation discretization."""

    interval_count: int = 400

    @property
    def name(self) -> str:
        return "toppra (library)"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        toppra = import_toppra()
        start_time = time.perf_counter()
        discretized = discretize_problem(
            problem.resolve_path(), problem.limits, self.interval_count
        )
        limits = problem.limits
        constraints = [
            toppra.constraint.JointVelocityConstraint(
                np.column_stack([-limits.velocity, limits.velocity])
            ),
            toppra.constraint.JointAccelerationConstraint(
                np.column_stack([-limits.acceleration, limits.acceleration]),
                discretization_scheme=toppra.constraint.DiscretizationType.Interpolation,
            ),
        ]
        instance = toppra.algorithm.TOPPRA(
            constraints,
            build_toppra_path(toppra, discretized.path),
            gridpoints=discretized.grid,
            solver_wrapper="seidel",
        )
        path_speeds = instance.compute_parameterization(0.0, 0.0)[1]
        if path_speeds is None or np.any(np.isnan(path_speeds)):
            raise ValueError("toppra found no parameterization")
        return build_profile_result(
            self.name,
            discretized,
            np.asarray(path_speeds, dtype=np.float64) ** 2,
            time.perf_counter() - start_time,
        )


def import_toppra():
    """Returns the `toppra` module without its import-time noise."""
    with warnings.catch_warnings():
        # toppra 0.6 has invalid escape sequences in its docstrings.
        warnings.simplefilter("ignore", SyntaxWarning)
        import toppra
    logging.getLogger("toppra").setLevel(logging.WARNING)
    return toppra


def build_toppra_path(toppra, path: GeometricPath):
    """Returns `path` as a toppra geometric path object."""

    # toppra requires its path objects to inherit from AbstractGeometricPath.
    class WrappedPath(toppra.interpolator.AbstractGeometricPath):
        def __call__(self, path_positions, order: int = 0) -> NDArray[np.float64]:
            positions = np.asarray(path_positions, dtype=np.float64)
            values = path.evaluate(np.atleast_1d(positions), order)
            return values[0] if positions.ndim == 0 else values

        @property
        def dof(self) -> int:
            return path.dof

        @property
        def path_interval(self) -> NDArray[np.float64]:
            return np.array([0.0, path.length])

        @property
        def waypoints(self):
            return None

    return WrappedPath()
