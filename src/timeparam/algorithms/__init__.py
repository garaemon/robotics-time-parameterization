"""Time parameterization algorithms that share the `TimeParameterizer` API."""

from timeparam.algorithms.convex import ConvexOptimization
from timeparam.algorithms.fixed_time_scaling import (
    QuinticTimeScaling,
    TrapezoidalTimeScaling,
)
from timeparam.algorithms.iptp import IterativeParabolicTimeParameterization
from timeparam.algorithms.isp import IterativeSplineParameterization
from timeparam.algorithms.jerk_limited import JerkLimitedWaypoints
from timeparam.algorithms.numerical_integration import NumericalIntegration
from timeparam.algorithms.reachability import ReachabilityAnalysis
from timeparam.algorithms.ruckig_waypoints import RuckigWaypoints
from timeparam.algorithms.toppra_library import ToppraLibrary
from timeparam.algorithms.totg import TimeOptimalTrajectoryGeneration

__all__ = [
    "ConvexOptimization",
    "IterativeParabolicTimeParameterization",
    "IterativeSplineParameterization",
    "JerkLimitedWaypoints",
    "NumericalIntegration",
    "QuinticTimeScaling",
    "ReachabilityAnalysis",
    "RuckigWaypoints",
    "TimeOptimalTrajectoryGeneration",
    "ToppraLibrary",
    "TrapezoidalTimeScaling",
]
