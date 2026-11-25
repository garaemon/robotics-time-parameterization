"""Metrics that compare trajectories against joint limits."""

from dataclasses import dataclass

import numpy as np

from timeparam.limits import KinematicLimits
from timeparam.trajectory import Trajectory


@dataclass(frozen=True)
class LimitUsage:
    """Peak |value| / limit over all joints and samples.

    A ratio above 1 means a limit violation. `jerk` comes from finite
    differences, so a profile with acceleration jumps reports a large jerk.
    `jerk` is None when the limits have no jerk bound.
    """

    velocity: float
    acceleration: float
    jerk: float | None


def compute_limit_usage(
    trajectory: Trajectory, limits: KinematicLimits, sample_count: int = 4001
) -> LimitUsage:
    """Returns the peak usage of each limit on a uniform time grid."""
    times = np.linspace(0.0, trajectory.duration, sample_count)
    samples = trajectory.sample(times)
    jerk_usage = None
    if limits.jerk is not None:
        jerks = np.gradient(samples.accelerations, times, axis=0)
        jerk_usage = float(np.max(np.abs(jerks) / limits.jerk))
    return LimitUsage(
        velocity=float(np.max(np.abs(samples.velocities) / limits.velocity)),
        acceleration=float(np.max(np.abs(samples.accelerations) / limits.acceleration)),
        jerk=jerk_usage,
    )
