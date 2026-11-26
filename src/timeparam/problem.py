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
    The robot ends at rest. It starts with `initial_velocity` (rad/s) and
    `initial_acceleration` (rad/s^2), or at rest when they are None.
    Algorithms that assume a rest start, such as TOTG and IPTP, ignore both.
    """

    waypoints: NDArray[np.float64]
    limits: KinematicLimits
    path: GeometricPath | None = None
    initial_velocity: NDArray[np.float64] | None = None
    initial_acceleration: NDArray[np.float64] | None = None

    def __post_init__(self) -> None:
        waypoints = convert_to_waypoint_array(self.waypoints)
        object.__setattr__(self, "waypoints", waypoints)
        if waypoints.shape[1] != self.limits.dof:
            raise ValueError("waypoints and limits disagree on the joint count")
        for name in ("initial_velocity", "initial_acceleration"):
            value = getattr(self, name)
            if value is None:
                continue
            vector = np.asarray(value, dtype=np.float64)
            if vector.shape != (self.limits.dof,):
                raise ValueError(f"{name} must have one entry per joint")
            object.__setattr__(self, name, vector)

    @property
    def dof(self) -> int:
        """Returns the number of joints."""
        return self.limits.dof

    @property
    def starts_moving(self) -> bool:
        """Returns True when the initial velocity is nonzero."""
        return bool(np.any(self.start_velocity != 0.0))

    @property
    def start_velocity(self) -> NDArray[np.float64]:
        """Returns the initial joint velocity, zero when unset."""
        if self.initial_velocity is None:
            return np.zeros(self.dof)
        return self.initial_velocity

    @property
    def start_acceleration(self) -> NDArray[np.float64]:
        """Returns the initial joint acceleration, zero when unset."""
        if self.initial_acceleration is None:
            return np.zeros(self.dof)
        return self.initial_acceleration

    def resolve_path(self) -> GeometricPath:
        """Returns `path`, or a spline through the waypoints when it is None.

        When the robot starts moving, the spline leaves the first waypoint
        along the initial velocity, so a path-based algorithm can keep that
        velocity.
        """
        if self.path is not None:
            return self.path
        if not self.starts_moving:
            return SplinePath(self.waypoints)
        velocity = self.start_velocity
        return SplinePath(
            self.waypoints, start_tangent=velocity / np.linalg.norm(velocity)
        )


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
