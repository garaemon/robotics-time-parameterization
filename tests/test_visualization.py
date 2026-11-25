import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402

from timeparam import (  # noqa: E402
    IterativeParabolicTimeParameterization,
    KinematicLimits,
    Problem,
    ReachabilityAnalysis,
    TimeOptimalTrajectoryGeneration,
)
from timeparam.visualization import (  # noqa: E402
    pick_algorithm_color,
    plot_joint_profiles,
    plot_joint_space_paths,
    plot_phase_plane,
    plot_timing_summary,
)

PROBLEM = Problem(
    waypoints=np.array([[0.0, 0.0], [1.0, 0.5], [1.5, 1.5]]),
    limits=KinematicLimits(velocity=[1.0, 1.0], acceleration=[2.0, 2.0], jerk=[20, 20]),
)


@pytest.fixture(scope="module")
def results():
    algorithms = [
        ReachabilityAnalysis(interval_count=100),
        TimeOptimalTrajectoryGeneration(interval_count=100),
        IterativeParabolicTimeParameterization(),
    ]
    return [algorithm.parameterize(PROBLEM) for algorithm in algorithms]


def test_joint_profiles_should_have_one_panel_per_algorithm_and_quantity(results):
    figure = plot_joint_profiles(results, PROBLEM.limits, joint=0)
    assert len(figure.axes) == 3 * len(results)
    plt.close(figure)


def test_phase_plane_should_skip_results_without_profile(results):
    figure = plot_phase_plane(results)
    labels = figure.axes[0].get_legend_handles_labels()[1]
    assert "IPTP" not in labels
    plt.close(figure)


def test_timing_summary_should_have_duration_and_computation_panels(results):
    figure = plot_timing_summary(results)
    assert len(figure.axes) == 2
    plt.close(figure)


def test_joint_space_paths_should_draw_every_result(results):
    figure = plot_joint_space_paths(results, PROBLEM, joints=(0, 1))
    labels = figure.axes[0].get_legend_handles_labels()[1]
    assert {"TOPP-RA", "TOTG", "IPTP"} <= set(labels)
    plt.close(figure)


def test_algorithm_color_should_not_depend_on_result_order():
    assert pick_algorithm_color("TOTG") == pick_algorithm_color("TOTG")
    assert pick_algorithm_color("TOTG") != pick_algorithm_color("TOPP-RA")
