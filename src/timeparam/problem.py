"""The input and output types shared by every algorithm."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from timeparam.limits import KinematicLimits
from timeparam.path import GeometricPath, SplinePath, convert_to_waypoint_array
from timeparam.trajectory import PhaseProfile, Trajectory


@dataclass(frozen=True)
class Problem:
    """A time parameterization problem: waypoints, limits, and an optional path.

    Path-based algorithms parameterize `path`. When `path` is None, they use a
    natural cubic spline through the waypoints. Waypoint-based algorithms,
    such as TOTG and IPTP, build their own interpolation from `waypoints`.
    The robot starts and ends at rest.
    """

    waypoints: NDArray[np.float64]
    limits: KinematicLimits
    path: GeometricPath | None = None

    def __post_init__(self) -> None:
        waypoints = convert_to_waypoint_array(self.waypoints)
        object.__setattr__(self, "waypoints", waypoints)
        if waypoints.shape[1] != self.limits.dof:
            raise ValueError("waypoints and limits disagree on the joint count")

    @property
    def dof(self) -> int:
        """Returns the number of joints."""
        return self.limits.dof

    def resolve_path(self) -> GeometricPath:
        """Returns `path`, or a spline through the waypoints when it is None."""
        if self.path is not None:
            return self.path
        return SplinePath(self.waypoints)


@dataclass(frozen=True)
class ParameterizationResult:
    """The output of one algorithm on one problem.

    `computation_time` is the wall-clock time of the algorithm in seconds.
    `path` and `phase_profile` are set only by path-based algorithms.
    """

    algorithm: str
    trajectory: Trajectory
    computation_time: float
    path: GeometricPath | None = None
    phase_profile: PhaseProfile | None = None


class TimeParameterizer(Protocol):
    """An algorithm that turns a `Problem` into a timed trajectory."""

    @property
    def name(self) -> str: ...

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        """Returns the trajectory, or raises `ValueError` if none is found."""
        ...
