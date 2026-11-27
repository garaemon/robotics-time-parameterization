"""Golden outputs that the TypeScript port in web/ must reproduce.

Usage:
    uv run python -m timeparam.golden web/test/fixtures/golden.json
"""

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from timeparam.algorithms import (
    ConvexOptimization,
    IterativeParabolicTimeParameterization,
    IterativeSplineParameterization,
    JerkLimitedWaypoints,
    NumericalIntegration,
    QuinticTimeScaling,
    ReachabilityAnalysis,
    TimeOptimalTrajectoryGeneration,
    TrapezoidalTimeScaling,
)
from timeparam.limits import KinematicLimits
from timeparam.problem import Problem, TimeParameterizer

# Coarse settings keep the fixture small; the algorithms do not change.
INTERVAL_COUNT = 100
WAYPOINT_SAMPLE_COUNT = 30
TIME_SAMPLE_COUNT = 41
SIGNIFICANT_DIGITS = 13


@dataclass(frozen=True)
class GoldenCase:
    """A named problem for the fixture."""

    name: str
    problem: Problem


def build_algorithms() -> list[TimeParameterizer]:
    """Returns every algorithm that the TypeScript port implements."""
    return [
        ReachabilityAnalysis(INTERVAL_COUNT),
        ConvexOptimization(INTERVAL_COUNT),
        NumericalIntegration(INTERVAL_COUNT),
        TimeOptimalTrajectoryGeneration(interval_count=INTERVAL_COUNT),
        IterativeParabolicTimeParameterization(sample_count=WAYPOINT_SAMPLE_COUNT),
        IterativeSplineParameterization(sample_count=WAYPOINT_SAMPLE_COUNT),
        JerkLimitedWaypoints(),
        JerkLimitedWaypoints(pass_through=True),
        QuinticTimeScaling(INTERVAL_COUNT),
        TrapezoidalTimeScaling(interval_count=INTERVAL_COUNT),
    ]


def build_figure_eight_waypoints(dof: int, count: int) -> NDArray[np.float64]:
    """Returns joint waypoints that trace a figure eight in every joint pair.

    The shape mimics IK solutions for a figure-eight hand target.
    """
    angles = np.linspace(0.0, 2.0 * np.pi, count)
    joints = np.arange(dof)
    amplitudes = 0.3 + 0.05 * (joints % 3)
    return (
        0.1 * joints
        + amplitudes * np.sin(angles[:, None] + 0.2 * joints)
        + 0.5 * amplitudes * np.sin(2.0 * angles[:, None])
    )


def build_limits(dof: int) -> KinematicLimits:
    """Returns limits that vary by joint so different joints bind."""
    joints = np.arange(dof, dtype=np.float64)
    return KinematicLimits(
        velocity=1.0 + 0.25 * (joints % 4),
        acceleration=2.0 + 0.5 * (joints % 3),
        jerk=20.0 + 5.0 * (joints % 2),
    )


def build_cases() -> list[GoldenCase]:
    """Returns the arm and dual-arm problems, from rest and while moving."""
    arm_waypoints = build_figure_eight_waypoints(6, 9)
    arm_limits = build_limits(6)
    tangent = arm_waypoints[1] - arm_waypoints[0]
    return [
        GoldenCase("arm_rest", Problem(arm_waypoints, arm_limits)),
        GoldenCase(
            "arm_moving",
            Problem(
                arm_waypoints,
                arm_limits,
                initial_velocity=0.6 * tangent / np.linalg.norm(tangent)
                + np.array([0.05, -0.05, 0.0, 0.02, 0.0, -0.03]),
                initial_acceleration=np.linspace(-0.5, 0.5, 6),
            ),
        ),
        GoldenCase(
            "dual_arm_rest",
            Problem(build_figure_eight_waypoints(14, 7), build_limits(14)),
        ),
    ]


def round_values(values: NDArray[np.float64]) -> list:
    """Returns the array as nested lists rounded to the fixture precision."""
    return np.vectorize(lambda value: float(f"{value:.{SIGNIFICANT_DIGITS}g}"))(
        np.asarray(values, dtype=np.float64)
    ).tolist()


def describe_problem(problem: Problem) -> dict:
    """Returns the problem as JSON-ready data."""
    return {
        "waypoints": round_values(problem.waypoints),
        "velocity": round_values(problem.limits.velocity),
        "acceleration": round_values(problem.limits.acceleration),
        "jerk": round_values(np.asarray(problem.limits.jerk)),
        "initialVelocity": round_values(problem.start_velocity),
        "initialAcceleration": round_values(problem.start_acceleration),
    }


def describe_result(algorithm: TimeParameterizer, problem: Problem) -> dict:
    """Returns the duration, samples, and phase profile of one run."""
    result = algorithm.parameterize(problem)
    trajectory = result.trajectory
    times = np.linspace(0.0, trajectory.duration, TIME_SAMPLE_COUNT)
    samples = trajectory.sample(times)
    entry = {
        "algorithm": algorithm.name,
        "duration": float(trajectory.duration),
        "times": round_values(times),
        "positions": round_values(samples.positions),
        "velocities": round_values(samples.velocities),
        "accelerations": round_values(samples.accelerations),
    }
    if result.phase_profile is not None:
        entry["grid"] = round_values(result.phase_profile.grid)
        entry["squaredSpeeds"] = round_values(result.phase_profile.squared_speeds)
    return entry


def build_golden_fixtures() -> dict:
    """Returns every case with the output of every algorithm."""
    return {
        "settings": {
            "intervalCount": INTERVAL_COUNT,
            "waypointSampleCount": WAYPOINT_SAMPLE_COUNT,
        },
        "cases": [
            {
                "name": case.name,
                "problem": describe_problem(case.problem),
                "results": [
                    describe_result(algorithm, case.problem)
                    for algorithm in build_algorithms()
                ],
            }
            for case in build_cases()
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    arguments = parser.parse_args()
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(build_golden_fixtures()) + "\n")


if __name__ == "__main__":
    main()
