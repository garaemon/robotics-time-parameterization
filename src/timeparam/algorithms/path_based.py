"""Helpers shared by the algorithms that parameterize a fixed geometric path."""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from timeparam.limits import KinematicLimits
from timeparam.path import GeometricPath
from timeparam.phase_plane import (
    PathConstraints,
    build_kinematic_constraints,
    build_path_grid,
    compute_maximum_velocity_curve,
)
from timeparam.problem import ParameterizationResult
from timeparam.trajectory import PhaseProfile, PhaseProfileTrajectory


@dataclass(frozen=True)
class DiscretizedProblem:
    """A path, its grid, the constraints on that grid, and the MVC."""

    path: GeometricPath
    constraints: PathConstraints
    maximum_velocity_curve: NDArray[np.float64]

    @property
    def grid(self) -> NDArray[np.float64]:
        """Returns the path positions of the grid points."""
        return self.constraints.grid

    @property
    def steps(self) -> NDArray[np.float64]:
        """Returns the length of each grid interval."""
        return np.diff(self.constraints.grid)


def discretize_problem(
    path: GeometricPath, limits: KinematicLimits, interval_count: int
) -> DiscretizedProblem:
    """Returns the discretized constraints and the MVC of a path."""
    grid = build_path_grid(path, interval_count)
    constraints = build_kinematic_constraints(path, limits, grid)
    return DiscretizedProblem(
        path=path,
        constraints=constraints,
        maximum_velocity_curve=compute_maximum_velocity_curve(constraints),
    )


def compute_initial_squared_speed(
    path: GeometricPath, initial_velocity: NDArray[np.float64]
) -> float:
    """Returns x = sdot^2 at s = 0 that best matches the joint velocity.

    The path speed is the projection of the velocity onto q'(0). A velocity
    against the path direction gives 0, since sdot cannot be negative.
    """
    tangent = path.evaluate(np.array([0.0]), 1)[0]
    path_speed = float(tangent @ initial_velocity) / float(tangent @ tangent)
    return max(path_speed, 0.0) ** 2


def build_profile_result(
    algorithm: str,
    discretized: DiscretizedProblem,
    squared_speeds: NDArray[np.float64],
    computation_time: float,
) -> ParameterizationResult:
    """Returns a result that follows `discretized.path` with the given profile."""
    profile = PhaseProfile(
        grid=discretized.grid,
        squared_speeds=np.maximum(squared_speeds, 0.0),
        maximum_velocity_curve=discretized.maximum_velocity_curve,
    )
    return ParameterizationResult(
        algorithm=algorithm,
        trajectory=PhaseProfileTrajectory(discretized.path, profile),
        computation_time=computation_time,
        path=discretized.path,
        phase_profile=profile,
    )
