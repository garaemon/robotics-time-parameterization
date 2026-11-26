"""Runs every algorithm on one problem, prints a table, and saves figures.

Usage:
    uv run python examples/compare_algorithms.py \
        --output-dir docs/images
"""

import argparse
from pathlib import Path

import numpy as np

from timeparam import (
    ConvexOptimization,
    IterativeParabolicTimeParameterization,
    IterativeSplineParameterization,
    KinematicLimits,
    NumericalIntegration,
    ParameterizationResult,
    Problem,
    QuinticTimeScaling,
    ReachabilityAnalysis,
    RuckigWaypoints,
    TimeOptimalTrajectoryGeneration,
    TimeParameterizer,
    ToppraLibrary,
    TrapezoidalTimeScaling,
    compute_limit_usage,
)
from timeparam.visualization import (
    plot_joint_profiles,
    plot_joint_space_paths,
    plot_phase_plane,
    plot_timing_summary,
)


def build_example_problem() -> Problem:
    """Returns a 3-joint problem with a curved path through 5 waypoints."""
    return Problem(
        waypoints=np.array(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.5, -0.5],
                [1.5, 1.5, 0.0],
                [0.5, 2.0, 1.0],
                [0.0, 1.0, 1.5],
            ]
        ),
        limits=KinematicLimits(
            velocity=np.array([1.0, 1.5, 2.0]),
            acceleration=np.array([2.0, 3.0, 4.0]),
            jerk=np.array([20.0, 30.0, 40.0]),
        ),
    )


def list_algorithms() -> list[TimeParameterizer]:
    """Returns every algorithm in the library with default options."""
    return [
        ReachabilityAnalysis(),
        ConvexOptimization(),
        NumericalIntegration(),
        ToppraLibrary(),
        TimeOptimalTrajectoryGeneration(),
        IterativeParabolicTimeParameterization(),
        IterativeSplineParameterization(),
        RuckigWaypoints(),
        QuinticTimeScaling(),
        TrapezoidalTimeScaling(),
    ]


def print_summary(results: list[ParameterizationResult], problem: Problem) -> None:
    """Prints duration, computation time, and peak limit usage per algorithm."""
    print(
        f"{'algorithm':24s} {'duration':>9s} {'compute':>10s} "
        f"{'vel':>6s} {'acc':>6s} {'jerk':>7s}"
    )
    for result in results:
        usage = compute_limit_usage(result.trajectory, problem.limits)
        jerk = "-" if usage.jerk is None else f"{usage.jerk:7.1f}"
        print(
            f"{result.algorithm:24s} {result.trajectory.duration:8.3f}s "
            f"{1e3 * result.computation_time:8.1f}ms "
            f"{usage.velocity:6.3f} {usage.acceleration:6.3f} {jerk:>7s}"
        )


def save_figures(
    results: list[ParameterizationResult], problem: Problem, output_dir: Path
) -> None:
    """Writes the comparison figures as PNG files into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    figures = {
        "joint_profiles.png": plot_joint_profiles(results, problem.limits, joint=0),
        "phase_plane.png": plot_phase_plane(results),
        "timing_summary.png": plot_timing_summary(results),
        "joint_space_paths.png": plot_joint_space_paths(results, problem, (0, 1)),
    }
    for file_name, figure in figures.items():
        figure.savefig(output_dir / file_name, dpi=120)
        print(f"saved {output_dir / file_name}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("docs/images"))
    arguments = parser.parse_args()
    problem = build_example_problem()
    results = [algorithm.parameterize(problem) for algorithm in list_algorithms()]
    print_summary(results, problem)
    save_figures(results, problem, arguments.output_dir)


if __name__ == "__main__":
    main()
