"""Matplotlib figures that compare time parameterization results."""

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

import numpy as np
from matplotlib.axes import Axes
from matplotlib.figure import Figure

from timeparam.limits import KinematicLimits
from timeparam.problem import ParameterizationResult, Problem

# Categorical slots of the validated default palette, assigned to algorithms
# in a fixed order so that a color always means the same algorithm.
ALGORITHM_COLORS = {
    "TOPP-RA": "#2a78d6",
    "Convex optimization": "#eb6834",
    "Numerical integration": "#1baf7a",
    "toppra (library)": "#eda100",
    "TOTG": "#e87ba4",
    "IPTP": "#008300",
    "ISP": "#6250d6",
    "Ruckig": "#e34948",
}
# Algorithms outside the table share a neutral color instead of a new hue.
OTHER_COLOR = "#898781"
SURFACE_COLOR = "#fcfcfb"
PRIMARY_TEXT_COLOR = "#0b0b0b"
SECONDARY_TEXT_COLOR = "#52514e"
MUTED_COLOR = "#898781"
GRID_COLOR = "#e1e0d9"
LINE_WIDTH = 2.0
# Each earlier series is drawn this much wider, so identical curves from
# different algorithms stay visible as colored outlines around each other.
LINE_WIDTH_STEP = 1.2
PROFILE_SAMPLE_COUNT = 1500


@dataclass(frozen=True)
class ProfileQuantity:
    """One row of the joint profile figure."""

    label: str
    unit: str
    limit: float | None


def compute_line_width(series_index: int, series_count: int) -> float:
    """Returns the line width of a series; the last series is the thinnest."""
    return LINE_WIDTH + LINE_WIDTH_STEP * (series_count - 1 - series_index)


def pick_algorithm_color(algorithm: str) -> str:
    """Returns the fixed color of an algorithm."""
    return ALGORITHM_COLORS.get(algorithm, OTHER_COLOR)


def create_figure(width: float, height: float) -> Figure:
    """Returns an empty figure on the chart surface color."""
    return Figure(
        figsize=(width, height), facecolor=SURFACE_COLOR, layout="constrained"
    )


def style_axes(axes: Axes, title: str, x_label: str, y_label: str) -> None:
    """Applies recessive grid, muted axes, and text colors to `axes`."""
    axes.set_facecolor(SURFACE_COLOR)
    axes.grid(True, color=GRID_COLOR, linewidth=0.8)
    axes.set_axisbelow(True)
    for side in ("top", "right"):
        axes.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        axes.spines[side].set_color(MUTED_COLOR)
    axes.tick_params(colors=SECONDARY_TEXT_COLOR, labelsize=9)
    axes.set_title(title, color=PRIMARY_TEXT_COLOR, fontsize=11, loc="left")
    axes.set_xlabel(x_label, color=SECONDARY_TEXT_COLOR, fontsize=9)
    axes.set_ylabel(y_label, color=SECONDARY_TEXT_COLOR, fontsize=9)


def add_legend(axes: Axes, location: Literal["best", "lower right"] = "best") -> None:
    """Adds a legend whose labels use text colors, not series colors."""
    legend = axes.legend(frameon=False, fontsize=9, loc=location)
    for text in legend.get_texts():
        text.set_color(SECONDARY_TEXT_COLOR)


def draw_limit_band(axes: Axes, limit: float, label: str) -> None:
    """Draws dashed lines at +limit and -limit with a direct label."""
    for sign in (1.0, -1.0):
        axes.axhline(sign * limit, color=MUTED_COLOR, linestyle="--", linewidth=1.0)
    axes.annotate(
        label,
        xy=(1.0, limit),
        xycoords=("axes fraction", "data"),
        xytext=(-4, 3),
        textcoords="offset points",
        ha="right",
        color=SECONDARY_TEXT_COLOR,
        fontsize=8,
    )


def plot_joint_profiles(
    results: Sequence[ParameterizationResult], limits: KinematicLimits, joint: int
) -> Figure:
    """Returns velocity, acceleration, and jerk of one joint over time as
    small multiples: one row per algorithm, one column per quantity.

    Dashed lines mark the limits. Jerk comes from finite differences. Its
    axis is clipped to three times the jerk limit because bang-bang profiles
    have unbounded jerk.
    """
    quantities = [
        ProfileQuantity("Velocity", "rad/s", float(limits.velocity[joint])),
        ProfileQuantity("Acceleration", "rad/s²", float(limits.acceleration[joint])),
        ProfileQuantity(
            "Jerk",
            "rad/s³",
            None if limits.jerk is None else float(limits.jerk[joint]),
        ),
    ]
    figure = create_figure(12.0, 1.7 * len(results) + 0.8)
    axes_grid = figure.subplots(
        len(results), len(quantities), sharex=True, sharey="col", squeeze=False
    )
    for row, result in enumerate(results):
        times = np.linspace(0.0, result.trajectory.duration, PROFILE_SAMPLE_COUNT)
        samples = result.trajectory.sample(times)
        series = [
            samples.velocities[:, joint],
            samples.accelerations[:, joint],
            np.gradient(samples.accelerations[:, joint], times),
        ]
        for column, (quantity, values) in enumerate(
            zip(quantities, series, strict=True)
        ):
            axes = axes_grid[row, column]
            axes.plot(
                times,
                values,
                color=pick_algorithm_color(result.algorithm),
                linewidth=LINE_WIDTH,
            )
            title = f"{result.algorithm}: {quantity.label.lower()}"
            style_axes(axes, title, "", quantity.unit)
            if quantity.limit is not None:
                draw_limit_band(axes, quantity.limit, "limit")
    if quantities[2].limit is not None:
        axes_grid[0, 2].set_ylim(-3 * quantities[2].limit, 3 * quantities[2].limit)
    for axes in axes_grid[-1]:
        axes.set_xlabel("Time [s]", color=SECONDARY_TEXT_COLOR, fontsize=9)
    figure.suptitle(f"Joint {joint} profiles", color=PRIMARY_TEXT_COLOR, fontsize=12)
    return figure


def plot_phase_plane(results: Sequence[ParameterizationResult]) -> Figure:
    """Returns the path speed sdot against s for path-based results.

    Thin dashed lines show each path's maximum velocity curve (MVC). Results
    without a phase profile, such as IPTP, are skipped.
    """
    figure = create_figure(9.0, 4.5)
    axes = figure.subplots()
    profiled = [result for result in results if result.phase_profile is not None]
    for series_index, result in enumerate(profiled):
        profile = result.phase_profile
        if profile is None:
            continue
        color = pick_algorithm_color(result.algorithm)
        axes.plot(
            profile.grid,
            profile.speeds,
            color=color,
            linewidth=compute_line_width(series_index, len(profiled)),
            label=result.algorithm,
        )
        if profile.maximum_velocity_curve is not None:
            curve = np.sqrt(np.clip(profile.maximum_velocity_curve, 0.0, None))
            axes.plot(profile.grid, curve, color=color, linewidth=1.0, linestyle=":")
    finite_speeds = [
        result.phase_profile.speeds.max()
        for result in profiled
        if result.phase_profile is not None
    ]
    if finite_speeds:
        axes.set_ylim(0.0, 1.6 * max(finite_speeds))
    style_axes(
        axes,
        "Phase plane (dotted: maximum velocity curve)",
        "Path position s",
        "Path speed ṡ [1/s]",
    )
    add_legend(axes)
    return figure


def plot_timing_summary(results: Sequence[ParameterizationResult]) -> Figure:
    """Returns two bar charts: trajectory duration and computation time.

    The measures have different units, so they get separate axes instead of
    one chart with two scales.
    """
    figure = create_figure(10.0, 0.45 * len(results) + 1.6)
    duration_axes, computation_axes = figure.subplots(1, 2, sharey=True)
    names = [result.algorithm for result in results]
    panels = [
        BarPanel(
            title="Duration",
            unit="s",
            values=[result.trajectory.duration for result in results],
            value_format="{:.3f} s",
        ),
        BarPanel(
            title="Computation time",
            unit="ms",
            values=[1e3 * result.computation_time for result in results],
            value_format="{:.1f} ms",
        ),
    ]
    for axes, panel in zip((duration_axes, computation_axes), panels, strict=True):
        draw_bar_panel(axes, names, panel)
    duration_axes.set_yticks(np.arange(len(names)), names)
    duration_axes.invert_yaxis()
    return figure


@dataclass(frozen=True)
class BarPanel:
    """One horizontal bar chart with one bar per algorithm."""

    title: str
    unit: str
    values: list[float]
    value_format: str


def draw_bar_panel(axes: Axes, names: list[str], panel: BarPanel) -> None:
    """Draws the bars of `panel` with their values as direct labels."""
    positions = np.arange(len(names))
    axes.barh(
        positions,
        panel.values,
        color=[pick_algorithm_color(name) for name in names],
        height=0.6,
    )
    for position, value in zip(positions, panel.values, strict=True):
        axes.annotate(
            panel.value_format.format(value),
            xy=(value, position),
            xytext=(4, 0),
            textcoords="offset points",
            va="center",
            color=SECONDARY_TEXT_COLOR,
            fontsize=8,
        )
    style_axes(axes, panel.title, panel.unit, "")
    axes.set_xlim(0.0, 1.25 * max(panel.values))


def plot_joint_space_paths(
    results: Sequence[ParameterizationResult],
    problem: Problem,
    joints: tuple[int, int],
) -> Figure:
    """Returns the geometric path of each result in the plane of two joints.

    The black markers are the problem waypoints. The view shows how TOTG's
    blends and Ruckig's straight segments differ from the spline path.
    """
    figure = create_figure(6.5, 6.0)
    axes = figure.subplots()
    first, second = joints
    for series_index, result in enumerate(results):
        times = np.linspace(0.0, result.trajectory.duration, PROFILE_SAMPLE_COUNT)
        positions = result.trajectory.sample(times).positions
        axes.plot(
            positions[:, first],
            positions[:, second],
            color=pick_algorithm_color(result.algorithm),
            linewidth=compute_line_width(series_index, len(results)),
            label=result.algorithm,
        )
    axes.plot(
        problem.waypoints[:, first],
        problem.waypoints[:, second],
        linestyle="none",
        marker="o",
        markersize=8,
        color=PRIMARY_TEXT_COLOR,
        markeredgecolor=SURFACE_COLOR,
        markeredgewidth=2,
        label="Waypoints",
    )
    axes.set_aspect("equal", adjustable="datalim")
    style_axes(
        axes, "Joint-space path", f"Joint {first} [rad]", f"Joint {second} [rad]"
    )
    add_legend(axes)
    return figure
