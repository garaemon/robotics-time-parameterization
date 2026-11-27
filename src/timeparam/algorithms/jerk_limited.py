"""A self-contained jerk-limited planner in the spirit of Ruckig.

`RuckigWaypoints` wraps the ruckig library, which has no TypeScript port.
This module plans the same kind of motion with closed-form pieces only, so
the web demo can run an identical copy in the browser:

- One axis moves with piecewise constant jerk. A profile changes velocity to
  a peak, cruises, and changes to the target velocity. The peak is the
  fastest one whose distance fits, found by sampling and bisection.
- Several axes moving from rest to rest follow the straight line to the
  target, like ruckig's phase synchronization.
- Otherwise, every axis takes the slowest axis's time, like ruckig's time
  synchronization.

By default, each segment between waypoints ends at rest, as in
`RuckigWaypoints`. With `pass_through`, inner waypoints are crossed at
TOPP-RA's velocity there, the approach of Ruckig Pro that the free ruckig
offers only through a cloud API.

Ruckig enumerates more profile shapes. From a moving state, the fastest
profile can change velocity slower than possible to fit the distance, which
this family cannot express, so the plan can take longer than ruckig's.
"""

import math
import time
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

from timeparam.algorithms.reachability import ReachabilityAnalysis
from timeparam.problem import ParameterizationResult, Problem
from timeparam.trajectory import TrajectorySamples

# Peak speeds tried before bisection, as fractions of the velocity limit.
# The tiny ones let a synchronized axis creep for as long as it must.
SPEED_FRACTIONS = tuple(
    [10.0**-exponent for exponent in range(9, 1, -1)]
    + [index / 64 for index in range(1, 65)]
)
# 60 halvings resolve a peak speed to below double precision.
BISECTION_STEPS = 60
# Relative slack on a negative cruise time caused by rounding.
CRUISE_TOLERANCE = 1e-12
# Each failed synchronization attempt lengthens the common duration this much.
SYNCHRONIZATION_GROWTH = 1.01
MAX_SYNCHRONIZATION_ATTEMPTS = 200
# Fractions of TOPP-RA's waypoint velocity tried before stopping there.
PASS_THROUGH_SCALES = (1.0, 0.7, 0.5, 0.3, 0.15)
# A pass-through attempt gives up early, since a lower velocity often fits.
PASS_THROUGH_ATTEMPTS = 30
PASS_THROUGH_INTERVAL_COUNT = 100


@dataclass(frozen=True)
class AxisLimits:
    """Bounds on |velocity|, |acceleration|, and |jerk| of one axis."""

    velocity: float
    acceleration: float
    jerk: float


@dataclass(frozen=True)
class AxisState:
    """Position, velocity, and acceleration of one axis."""

    position: float
    velocity: float
    acceleration: float


@dataclass(frozen=True)
class JerkPhase:
    """A span of `duration` seconds with constant `jerk`."""

    duration: float
    jerk: float


@dataclass(frozen=True)
class Segment:
    """Synchronized motion of every axis from `start_states`.

    `phases[axis]` covers `duration` seconds for every axis.
    """

    start_states: tuple[AxisState, ...]
    phases: tuple[tuple[JerkPhase, ...], ...]
    duration: float


def integrate_phase(state: AxisState, phase: JerkPhase) -> AxisState:
    """Returns the state after one phase."""
    elapsed = phase.duration
    return AxisState(
        position=state.position
        + state.velocity * elapsed
        + state.acceleration * elapsed**2 / 2
        + phase.jerk * elapsed**3 / 6,
        velocity=state.velocity
        + state.acceleration * elapsed
        + phase.jerk * elapsed**2 / 2,
        acceleration=state.acceleration + phase.jerk * elapsed,
    )


def integrate_phases(state: AxisState, phases: list[JerkPhase]) -> AxisState:
    """Returns the state after every phase in order."""
    current = state
    for phase in phases:
        current = integrate_phase(current, phase)
    return current


def sum_durations(phases: list[JerkPhase]) -> float:
    """Returns the total duration of the phases."""
    return sum(phase.duration for phase in phases)


def plan_velocity_change(
    velocity: float, acceleration: float, target_velocity: float, limits: AxisLimits
) -> list[JerkPhase]:
    """Returns the fastest phases from (velocity, acceleration) to
    (target_velocity, 0).

    The acceleration ramps to a peak, may hold there, and ramps back to 0.
    The peak is negative when the velocity must fall.
    """
    jerk = limits.jerk
    start_acceleration = min(
        max(acceleration, -limits.acceleration), limits.acceleration
    )
    settled_velocity = velocity + start_acceleration * abs(start_acceleration) / (
        2 * jerk
    )
    if target_velocity == settled_velocity:
        return drop_empty_phases(
            [
                JerkPhase(
                    abs(start_acceleration) / jerk,
                    -math.copysign(jerk, start_acceleration),
                )
            ]
        )
    direction = 1.0 if target_velocity > settled_velocity else -1.0
    gain = direction * (target_velocity - velocity)
    mirrored_acceleration = direction * start_acceleration
    peak_squared = jerk * gain + mirrored_acceleration**2 / 2
    if peak_squared <= limits.acceleration**2:
        peak = math.sqrt(peak_squared)
        hold = 0.0
    else:
        peak = limits.acceleration
        hold = (gain - (2 * peak**2 - mirrored_acceleration**2) / (2 * jerk)) / peak
    return drop_empty_phases(
        [
            JerkPhase((peak - mirrored_acceleration) / jerk, direction * jerk),
            JerkPhase(hold, 0.0),
            JerkPhase(peak / jerk, -direction * jerk),
        ]
    )


def drop_empty_phases(phases: list[JerkPhase]) -> list[JerkPhase]:
    """Returns the phases that last longer than zero."""
    return [phase for phase in phases if phase.duration > 0.0]


@dataclass(frozen=True)
class CruisePlan:
    """The pieces of a peak-cruise-brake profile for one peak velocity.

    `remaining` is the distance left for the cruise. The cruise time is
    remaining / peak_velocity, so the plan is valid when that is >= 0.
    """

    peak_velocity: float
    reach: list[JerkPhase]
    brake: list[JerkPhase]
    remaining: float

    @property
    def cruise_time(self) -> float:
        """Returns the time at the peak velocity, negative when invalid."""
        return self.remaining / self.peak_velocity

    @property
    def valid(self) -> bool:
        """Returns True when the cruise time is not negative."""
        scale = CRUISE_TOLERANCE * (1.0 + abs(self.remaining))
        return self.remaining * math.copysign(1.0, self.peak_velocity) >= -scale

    @property
    def duration(self) -> float:
        """Returns the total time of the profile."""
        return (
            sum_durations(self.reach)
            + max(self.cruise_time, 0.0)
            + sum_durations(self.brake)
        )

    def to_phases(self) -> list[JerkPhase]:
        """Returns the profile as one list of phases."""
        cruise = JerkPhase(max(self.cruise_time, 0.0), 0.0)
        return drop_empty_phases([*self.reach, cruise, *self.brake])


def build_cruise_plan(
    state: AxisState,
    target: float,
    peak_velocity: float,
    limits: AxisLimits,
    target_velocity: float = 0.0,
) -> CruisePlan:
    """Returns the profile that cruises at `peak_velocity` (nonzero) and
    ends at `target_velocity` with zero acceleration."""
    reach = plan_velocity_change(
        state.velocity, state.acceleration, peak_velocity, limits
    )
    reached = integrate_phases(state, reach)
    brake = plan_velocity_change(peak_velocity, 0.0, target_velocity, limits)
    braked = integrate_phases(
        AxisState(position=0.0, velocity=peak_velocity, acceleration=0.0), brake
    )
    return CruisePlan(
        peak_velocity=peak_velocity,
        reach=reach,
        brake=brake,
        remaining=target - reached.position - braked.position,
    )


@dataclass(frozen=True)
class PeakBracket:
    """Peak speeds in one direction whose plans last at least and at most
    the wanted duration."""

    direction: float
    slow_speed: float
    fast_speed: float


def find_fastest_plan(
    state: AxisState,
    target: float,
    limits: AxisLimits,
    direction: float,
    target_velocity: float = 0.0,
) -> CruisePlan | None:
    """Returns the fastest valid plan whose peak points in `direction`.

    The candidates are the highest valid peak and, when they point the same
    way, the start and target velocities: with a moving target, a cruise at
    one of those can beat a higher peak that needs extra ramps.
    Returns None when no sampled peak in that direction is valid.
    """
    speeds = [fraction * limits.velocity for fraction in SPEED_FRACTIONS]
    plans = [
        build_cruise_plan(state, target, direction * speed, limits, target_velocity)
        for speed in speeds
    ]
    valid_indices = [index for index, plan in enumerate(plans) if plan.valid]
    candidates = [
        plan
        for velocity in (state.velocity, target_velocity)
        if 0.0 < direction * velocity <= limits.velocity
        for plan in [
            build_cruise_plan(state, target, velocity, limits, target_velocity)
        ]
        if plan.valid
    ]
    if valid_indices:
        best = valid_indices[-1]
        candidates.append(
            plans[best]
            if best == len(speeds) - 1
            else bisect_highest_peak(
                state,
                target,
                limits,
                PeakBracket(direction, speeds[best], speeds[best + 1]),
                target_velocity,
            )
        )
    if not candidates:
        return None
    return min(candidates, key=lambda plan: plan.duration)


def bisect_highest_peak(
    state: AxisState,
    target: float,
    limits: AxisLimits,
    bracket: PeakBracket,
    target_velocity: float,
) -> CruisePlan:
    """Returns the valid plan with the highest peak inside `bracket`."""
    direction = bracket.direction
    low = bracket.slow_speed
    high = bracket.fast_speed
    for _ in range(BISECTION_STEPS):
        middle = 0.5 * (low + high)
        plan = build_cruise_plan(
            state, target, direction * middle, limits, target_velocity
        )
        if plan.valid:
            low = middle
        else:
            high = middle
    return build_cruise_plan(state, target, direction * low, limits, target_velocity)


def is_settled(state: AxisState, target: float, target_velocity: float) -> bool:
    """Returns True when the axis already rests on the target and should stay."""
    return (
        target_velocity == 0.0
        and state.position == target
        and state.velocity == 0.0
        and state.acceleration == 0.0
    )


def plan_time_optimal(
    state: AxisState, target: float, limits: AxisLimits, target_velocity: float = 0.0
) -> list[JerkPhase]:
    """Returns the fastest phases from `state` to `target`, arriving at
    `target_velocity` with zero acceleration."""
    if is_settled(state, target, target_velocity):
        return []
    plans = [
        plan
        for plan in (
            find_fastest_plan(state, target, limits, 1.0, target_velocity),
            find_fastest_plan(state, target, limits, -1.0, target_velocity),
        )
        if plan is not None
    ]
    if not plans:
        raise ValueError("no jerk-limited profile reaches the target")
    return min(plans, key=lambda plan: plan.duration).to_phases()


@dataclass(frozen=True)
class AxisGoal:
    """Where one axis starts, where it must arrive, and how fast."""

    start: AxisState
    target: float
    target_velocity: float
    limits: AxisLimits


@dataclass(frozen=True)
class DirectionalSearch:
    """Sampled plans whose peaks point one way, slowest peak first.

    The last plan is the fastest one in that direction.
    """

    direction: float
    speeds: list[float]
    plans: list[CruisePlan]

    @property
    def fastest(self) -> CruisePlan:
        """Returns the fastest plan in this direction."""
        return self.plans[-1]


@dataclass(frozen=True)
class DurationSearch:
    """What one axis needs to hit any duration, computed once per segment."""

    goal: AxisGoal
    settled: bool
    directions: list[DirectionalSearch]

    @property
    def fastest_duration(self) -> float:
        """Returns the shortest duration, or raises when none is reachable."""
        if self.settled:
            return 0.0
        if not self.directions:
            raise ValueError("no jerk-limited profile reaches the target")
        return min(search.fastest.duration for search in self.directions)


def prepare_duration_search(goal: AxisGoal) -> DurationSearch:
    """Returns the sampled plans of `goal` in both directions."""
    if is_settled(goal.start, goal.target, goal.target_velocity):
        return DurationSearch(goal, True, [])
    directions = []
    for direction in (1.0, -1.0):
        fastest = find_fastest_plan(
            goal.start, goal.target, goal.limits, direction, goal.target_velocity
        )
        if fastest is None:
            continue
        top_speed = abs(fastest.peak_velocity)
        speeds = [
            fraction * goal.limits.velocity
            for fraction in SPEED_FRACTIONS
            if fraction * goal.limits.velocity < top_speed
        ]
        plans = [
            build_cruise_plan(
                goal.start,
                goal.target,
                direction * speed,
                goal.limits,
                goal.target_velocity,
            )
            for speed in speeds
        ]
        directions.append(
            DirectionalSearch(direction, [*speeds, top_speed], [*plans, fastest])
        )
    return DurationSearch(goal, False, directions)


def find_duration_solver(
    search: DurationSearch, duration: float
) -> Callable[[], list[JerkPhase]] | None:
    """Returns a function that plans the searched axis for exactly `duration`
    s, or None when no sampled peak brackets it.

    Finding the bracket is cheap and the bisection is not, so the caller
    bisects only once every axis has a bracket.
    """
    if search.settled:
        return lambda: [JerkPhase(duration, 0.0)] if duration > 0.0 else []
    goal = search.goal
    for directional in search.directions:
        # The slowest axis asks for its own fastest duration, which the
        # sampled brackets below can miss by rounding.
        fastest = directional.fastest
        if abs(fastest.duration - duration) <= CRUISE_TOLERANCE * duration:
            return lambda plan=fastest: pad_to_duration(plan.to_phases(), duration)
        speeds = directional.speeds
        plans = directional.plans
        for index in range(len(speeds) - 1, 0, -1):
            fast = plans[index]
            slow = plans[index - 1]
            if fast.valid and slow.valid and fast.duration <= duration <= slow.duration:
                bracket = PeakBracket(
                    directional.direction, speeds[index - 1], speeds[index]
                )
                return lambda bracket=bracket: bisect_duration(
                    goal.start,
                    goal.target,
                    goal.limits,
                    bracket,
                    duration,
                    goal.target_velocity,
                )
    return None


def plan_with_duration(
    state: AxisState,
    target: float,
    limits: AxisLimits,
    duration: float,
    target_velocity: float = 0.0,
) -> list[JerkPhase] | None:
    """Returns phases that reach `target` at `target_velocity` in exactly
    `duration` s, or None when the sampled peaks cannot hit it."""
    search = prepare_duration_search(AxisGoal(state, target, target_velocity, limits))
    solver = find_duration_solver(search, duration)
    return None if solver is None else solver()


def bisect_duration(
    state: AxisState,
    target: float,
    limits: AxisLimits,
    bracket: PeakBracket,
    duration: float,
    target_velocity: float,
) -> list[JerkPhase]:
    """Returns the plan between two peak speeds that lasts `duration`."""
    slow_speed = bracket.slow_speed
    fast_speed = bracket.fast_speed
    for _ in range(BISECTION_STEPS):
        middle = 0.5 * (slow_speed + fast_speed)
        plan = build_cruise_plan(
            state, target, bracket.direction * middle, limits, target_velocity
        )
        if plan.valid and plan.duration <= duration:
            fast_speed = middle
        else:
            slow_speed = middle
    plan = build_cruise_plan(
        state, target, bracket.direction * fast_speed, limits, target_velocity
    )
    return pad_to_duration(plan.to_phases(), duration)


def pad_to_duration(phases: list[JerkPhase], duration: float) -> list[JerkPhase]:
    """Returns the phases with a final zero-jerk span up to `duration`.

    Bisection leaves a plan short by up to its resolution, so the span makes
    every axis end at the same instant. It moves the axis by under 1e-15.
    """
    padding = duration - sum_durations(phases)
    return drop_empty_phases([*phases, JerkPhase(max(padding, 0.0), 0.0)])


def plan_segment(
    start_states: list[AxisState],
    targets: NDArray[np.float64],
    limits: list[AxisLimits],
    target_velocities: NDArray[np.float64] | None = None,
    max_attempts: int = MAX_SYNCHRONIZATION_ATTEMPTS,
    max_duration: float = math.inf,
) -> Segment:
    """Returns the synchronized motion of every axis to `targets`.

    Each axis arrives at its `target_velocities` entry, or at rest when it is
    None, with zero acceleration. Raises ValueError when the axes cannot be
    synchronized within `max_attempts` growths of the duration, or not
    within `max_duration` s.
    """
    end_velocities = (
        np.zeros(len(start_states))
        if target_velocities is None
        else np.asarray(target_velocities, dtype=np.float64)
    )
    at_rest = all(
        state.velocity == 0.0 and state.acceleration == 0.0 for state in start_states
    )
    if at_rest and not np.any(end_velocities):
        return plan_straight_segment(start_states, targets, limits)
    return plan_timed_segment(
        [
            AxisGoal(state, float(target), float(velocity), axis_limits)
            for state, target, velocity, axis_limits in zip(
                start_states, targets, end_velocities, limits, strict=True
            )
        ],
        max_attempts,
        max_duration,
    )


def plan_straight_segment(
    start_states: list[AxisState],
    targets: NDArray[np.float64],
    limits: list[AxisLimits],
) -> Segment:
    """Returns rest-to-rest motion along the straight line to `targets`.

    The line is planned once as s from 0 to 1, with each limit divided by
    the axis's distance. Every axis then scales the same jerk profile.
    """
    distances = [
        float(target) - state.position
        for state, target in zip(start_states, targets, strict=True)
    ]
    moving = [index for index, distance in enumerate(distances) if distance != 0.0]
    if not moving:
        return Segment(tuple(start_states), tuple(() for _ in start_states), 0.0)
    line_limits = AxisLimits(
        velocity=min(limits[i].velocity / abs(distances[i]) for i in moving),
        acceleration=min(limits[i].acceleration / abs(distances[i]) for i in moving),
        jerk=min(limits[i].jerk / abs(distances[i]) for i in moving),
    )
    line_phases = plan_time_optimal(
        AxisState(position=0.0, velocity=0.0, acceleration=0.0), 1.0, line_limits
    )
    return Segment(
        start_states=tuple(start_states),
        phases=tuple(
            tuple(
                JerkPhase(phase.duration, phase.jerk * distance)
                for phase in line_phases
            )
            for distance in distances
        ),
        duration=sum_durations(line_phases),
    )


def plan_timed_segment(
    goals: list[AxisGoal], max_attempts: int, max_duration: float
) -> Segment:
    """Returns motion in which every axis takes the slowest axis's time."""
    searches = [prepare_duration_search(goal) for goal in goals]
    duration = max(search.fastest_duration for search in searches)
    for _ in range(max_attempts):
        if duration > max_duration:
            break
        solvers = [find_duration_solver(search, duration) for search in searches]
        if all(solver is not None for solver in solvers):
            return Segment(
                start_states=tuple(goal.start for goal in goals),
                phases=tuple(tuple(solver()) for solver in solvers if solver),
                duration=duration,
            )
        duration *= SYNCHRONIZATION_GROWTH
    raise ValueError("the axes could not be synchronized")


def sample_segment(segment: Segment, elapsed: float) -> list[AxisState]:
    """Returns the state of every axis `elapsed` seconds into the segment."""
    states = []
    for start, phases in zip(segment.start_states, segment.phases, strict=True):
        current = start
        remaining = elapsed
        for phase in phases:
            if remaining <= phase.duration:
                current = integrate_phase(current, JerkPhase(remaining, phase.jerk))
                remaining = 0.0
                break
            current = integrate_phase(current, phase)
            remaining -= phase.duration
        if remaining > 0.0:
            current = integrate_phase(current, JerkPhase(remaining, 0.0))
        states.append(current)
    return states


class JerkLimitedTrajectory:
    """Segments played back to back."""

    def __init__(self, segments: list[Segment]) -> None:
        self._segments = segments
        durations = [segment.duration for segment in segments]
        self._segment_starts = np.concatenate([[0.0], np.cumsum(durations)])

    @property
    def duration(self) -> float:
        return float(self._segment_starts[-1])

    @property
    def waypoint_times(self) -> NDArray[np.float64]:
        """Returns the time at which the motion reaches each waypoint."""
        return self._segment_starts.copy()

    def sample(self, times: ArrayLike) -> TrajectorySamples:
        clipped_times = np.clip(np.atleast_1d(np.asarray(times, float)), 0, None)
        clipped_times = np.minimum(clipped_times, self.duration)
        indices = np.clip(
            np.searchsorted(self._segment_starts, clipped_times, side="right") - 1,
            0,
            len(self._segments) - 1,
        )
        states = [
            sample_segment(
                self._segments[index], float(moment - self._segment_starts[index])
            )
            for index, moment in zip(indices, clipped_times, strict=True)
        ]
        return TrajectorySamples(
            times=clipped_times,
            positions=np.array([[axis.position for axis in row] for row in states]),
            velocities=np.array([[axis.velocity for axis in row] for row in states]),
            accelerations=np.array(
                [[axis.acceleration for axis in row] for row in states]
            ),
        )


def compute_waypoint_velocities(problem: Problem) -> NDArray[np.float64]:
    """Returns the joint velocity of TOPP-RA's motion at each waypoint.

    TOPP-RA follows the spline through the waypoints, so q'(s) sdot at each
    knot is a pass-through velocity that already respects the velocity
    limit and leaves room to stop at the last waypoint.
    """
    result = ReachabilityAnalysis(PASS_THROUGH_INTERVAL_COUNT).parameterize(problem)
    path = result.path
    profile = result.phase_profile
    if path is None or profile is None:
        raise ValueError("TOPP-RA returned no phase profile")
    knots = path.breakpoints
    speeds = np.sqrt(np.interp(knots, profile.grid, profile.squared_speeds))
    velocities = path.evaluate(knots, 1) * speeds[:, None]
    velocities[-1] = 0.0
    return velocities


@dataclass(frozen=True)
class PlannedSegment:
    """A segment and the exact state it ends in, at a waypoint."""

    segment: Segment
    end_states: list[AxisState]


def plan_pass_through_segment(
    states: list[AxisState],
    target: NDArray[np.float64],
    velocity: NDArray[np.float64],
    limits: list[AxisLimits],
) -> PlannedSegment:
    """Returns the segment to `target`, passing it as fast as possible.

    A jerk-limited axis cannot always reach the wanted velocity in time, so
    the velocity is scaled down until the axes synchronize. TOPP-RA ignores
    jerk, so some velocities force an axis to back up and return; a plan
    slower than stopping at the waypoint is rejected for that reason.
    """
    stop = PlannedSegment(
        plan_segment(states, target, limits),
        build_end_states(target, np.zeros_like(velocity)),
    )
    if not np.any(velocity):
        return stop
    for scale in PASS_THROUGH_SCALES:
        end_velocity = scale * velocity
        try:
            segment = plan_segment(
                states,
                target,
                limits,
                end_velocity,
                PASS_THROUGH_ATTEMPTS,
                stop.segment.duration,
            )
        except ValueError:
            continue
        return PlannedSegment(segment, build_end_states(target, end_velocity))
    return stop


def build_end_states(
    target: NDArray[np.float64], velocity: NDArray[np.float64]
) -> list[AxisState]:
    """Returns the planned arrival states, free of integration rounding."""
    return [
        AxisState(float(position), float(axis_velocity), 0.0)
        for position, axis_velocity in zip(target, velocity, strict=True)
    ]


@dataclass(frozen=True)
class JerkLimitedWaypoints:
    """Jerk-limited motion through the raw problem waypoints.

    By default, the motion stops at every waypoint, like `RuckigWaypoints`,
    because the free ruckig plans waypoints only through a cloud API. With
    `pass_through`, each inner waypoint is crossed at TOPP-RA's velocity
    there, or a fraction of it when the jerk limit cannot reach it.
    When the limits have no jerk bound, the jerk limit defaults to
    `default_jerk_ratio` times the acceleration limit (1/s).
    """

    pass_through: bool = False
    default_jerk_ratio: float = 10.0

    @property
    def name(self) -> str:
        if self.pass_through:
            return "Jerk-limited pass-through"
        return "Jerk-limited (Ruckig-style)"

    def parameterize(self, problem: Problem) -> ParameterizationResult:
        start_time = time.perf_counter()
        limits = problem.limits
        jerk = (
            limits.jerk
            if limits.jerk is not None
            else self.default_jerk_ratio * limits.acceleration
        )
        axis_limits = [
            AxisLimits(float(velocity), float(acceleration), float(axis_jerk))
            for velocity, acceleration, axis_jerk in zip(
                limits.velocity, limits.acceleration, jerk, strict=True
            )
        ]
        segments = []
        states = [
            AxisState(float(position), float(velocity), float(acceleration))
            for position, velocity, acceleration in zip(
                problem.waypoints[0],
                problem.start_velocity,
                problem.start_acceleration,
                strict=True,
            )
        ]
        velocities = (
            compute_waypoint_velocities(problem)
            if self.pass_through
            else np.zeros_like(problem.waypoints)
        )
        for target, velocity in zip(problem.waypoints[1:], velocities[1:], strict=True):
            planned = plan_pass_through_segment(states, target, velocity, axis_limits)
            segments.append(planned.segment)
            states = planned.end_states
        return ParameterizationResult(
            algorithm=self.name,
            trajectory=JerkLimitedTrajectory(segments),
            computation_time=time.perf_counter() - start_time,
        )
