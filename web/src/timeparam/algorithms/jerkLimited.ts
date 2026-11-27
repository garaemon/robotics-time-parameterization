/** A jerk-limited planner in the spirit of Ruckig, ported from jerk_limited.py. */

import {
  getStartAcceleration,
  getStartVelocity,
  readClock,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import type { JointState, Trajectory } from '../trajectory';
import {
  at,
  clamp,
  computeCumulativeSum,
  createFilled,
  findIntervalIndex,
  type Matrix,
  type Vector,
} from '../vector';
import { ReachabilityAnalysis } from './reachability';

/** Peak speeds tried before bisection, as fractions of the velocity limit. */
const SPEED_FRACTIONS: readonly number[] = [
  ...[9, 8, 7, 6, 5, 4, 3, 2].map((exponent) => 10 ** -exponent),
  ...Array.from({ length: 64 }, (_, index) => (index + 1) / 64),
];
/** 60 halvings resolve a peak speed to below double precision. */
const BISECTION_STEPS = 60;
/** Relative slack on a negative cruise time caused by rounding. */
const CRUISE_TOLERANCE = 1e-12;
const SYNCHRONIZATION_GROWTH = 1.01;
const MAX_SYNCHRONIZATION_ATTEMPTS = 200;
/** Fractions of TOPP-RA's waypoint velocity tried before stopping there. */
const PASS_THROUGH_SCALES: readonly number[] = [1, 0.7, 0.5, 0.3, 0.15];
/** A pass-through attempt gives up early, since a lower velocity often fits. */
const PASS_THROUGH_ATTEMPTS = 30;
const PASS_THROUGH_INTERVAL_COUNT = 100;

export interface AxisLimits {
  readonly velocity: number;
  readonly acceleration: number;
  readonly jerk: number;
}

export interface AxisState {
  readonly position: number;
  readonly velocity: number;
  readonly acceleration: number;
}

export interface JerkPhase {
  readonly duration: number;
  readonly jerk: number;
}

/** Synchronized motion of every axis; `phases[axis]` covers `duration` seconds. */
export interface Segment {
  readonly startStates: readonly AxisState[];
  readonly phases: readonly (readonly JerkPhase[])[];
  readonly duration: number;
}

export function integratePhase(state: AxisState, phase: JerkPhase): AxisState {
  const elapsed = phase.duration;
  return {
    position:
      state.position +
      state.velocity * elapsed +
      (state.acceleration * elapsed ** 2) / 2 +
      (phase.jerk * elapsed ** 3) / 6,
    velocity: state.velocity + state.acceleration * elapsed + (phase.jerk * elapsed ** 2) / 2,
    acceleration: state.acceleration + phase.jerk * elapsed,
  };
}

export function integratePhases(state: AxisState, phases: readonly JerkPhase[]): AxisState {
  return phases.reduce(integratePhase, state);
}

export function sumDurations(phases: readonly JerkPhase[]): number {
  return phases.reduce((sum, phase) => sum + phase.duration, 0);
}

function dropEmptyPhases(phases: JerkPhase[]): JerkPhase[] {
  return phases.filter((phase) => phase.duration > 0);
}

/** Returns the fastest phases from (velocity, acceleration) to (targetVelocity, 0). */
export function planVelocityChange(
  velocity: number,
  acceleration: number,
  targetVelocity: number,
  limits: AxisLimits,
): JerkPhase[] {
  const jerk = limits.jerk;
  const startAcceleration = clamp(acceleration, -limits.acceleration, limits.acceleration);
  const settledVelocity = velocity + (startAcceleration * Math.abs(startAcceleration)) / (2 * jerk);
  if (targetVelocity === settledVelocity) {
    // Math.sign(0) is 0, while Python's copysign(jerk, 0.0) is +jerk; the phase is empty anyway.
    const sign = startAcceleration < 0 || Object.is(startAcceleration, -0) ? -1 : 1;
    return dropEmptyPhases([{ duration: Math.abs(startAcceleration) / jerk, jerk: -sign * jerk }]);
  }
  const direction = targetVelocity > settledVelocity ? 1 : -1;
  const gain = direction * (targetVelocity - velocity);
  const mirrored = direction * startAcceleration;
  const peakSquared = jerk * gain + mirrored ** 2 / 2;
  let peak: number;
  let hold: number;
  if (peakSquared <= limits.acceleration ** 2) {
    peak = Math.sqrt(peakSquared);
    hold = 0;
  } else {
    peak = limits.acceleration;
    hold = (gain - (2 * peak ** 2 - mirrored ** 2) / (2 * jerk)) / peak;
  }
  return dropEmptyPhases([
    { duration: (peak - mirrored) / jerk, jerk: direction * jerk },
    { duration: hold, jerk: 0 },
    { duration: peak / jerk, jerk: -direction * jerk },
  ]);
}

/** A peak-cruise-brake profile; valid when remaining / peakVelocity >= 0. */
interface CruisePlan {
  readonly peakVelocity: number;
  readonly reach: JerkPhase[];
  readonly brake: JerkPhase[];
  readonly remaining: number;
}

function getCruiseTime(plan: CruisePlan): number {
  return plan.remaining / plan.peakVelocity;
}

function isValid(plan: CruisePlan): boolean {
  const scale = CRUISE_TOLERANCE * (1 + Math.abs(plan.remaining));
  return plan.remaining * Math.sign(plan.peakVelocity) >= -scale;
}

function getPlanDuration(plan: CruisePlan): number {
  return sumDurations(plan.reach) + Math.max(getCruiseTime(plan), 0) + sumDurations(plan.brake);
}

function convertPlanToPhases(plan: CruisePlan): JerkPhase[] {
  return dropEmptyPhases([
    ...plan.reach,
    { duration: Math.max(getCruiseTime(plan), 0), jerk: 0 },
    ...plan.brake,
  ]);
}

/** Returns the plan that cruises at `peakVelocity` and ends at `targetVelocity`. */
function buildCruisePlan(
  state: AxisState,
  target: number,
  peakVelocity: number,
  limits: AxisLimits,
  targetVelocity: number,
): CruisePlan {
  const reach = planVelocityChange(state.velocity, state.acceleration, peakVelocity, limits);
  const reached = integratePhases(state, reach);
  const brake = planVelocityChange(peakVelocity, 0, targetVelocity, limits);
  const braked = integratePhases({ position: 0, velocity: peakVelocity, acceleration: 0 }, brake);
  return { peakVelocity, reach, brake, remaining: target - reached.position - braked.position };
}

/** Peak speeds in one direction whose plans bracket a wanted duration or validity. */
interface PeakBracket {
  readonly direction: number;
  readonly slowSpeed: number;
  readonly fastSpeed: number;
}

/** Where one axis starts, where it must arrive, and how fast. */
interface AxisGoal {
  readonly start: AxisState;
  readonly target: number;
  readonly targetVelocity: number;
  readonly limits: AxisLimits;
}

/** Returns the plan of `goal` that cruises at `peakVelocity`. */
function buildGoalPlan(goal: AxisGoal, peakVelocity: number): CruisePlan {
  return buildCruisePlan(goal.start, goal.target, peakVelocity, goal.limits, goal.targetVelocity);
}

/** Returns the first plan with the shortest duration, as Python's min() does. */
function pickFastest(plans: CruisePlan[]): CruisePlan {
  return plans.reduce((chosen, plan) =>
    getPlanDuration(plan) < getPlanDuration(chosen) ? plan : chosen,
  );
}

/**
 * Returns the fastest valid plan whose peak points in `direction`, or undefined.
 *
 * Besides the highest valid peak, a cruise at the start or target velocity is a
 * candidate: with a moving target, it can beat a higher peak that needs extra ramps.
 */
function findFastestPlan(goal: AxisGoal, direction: number): CruisePlan | undefined {
  const speeds = SPEED_FRACTIONS.map((fraction) => fraction * goal.limits.velocity);
  const plans = speeds.map((speed) => buildGoalPlan(goal, direction * speed));
  let best = -1;
  plans.forEach((plan, index) => {
    if (isValid(plan)) {
      best = index;
    }
  });
  const candidates = [goal.start.velocity, goal.targetVelocity]
    .filter((velocity) => direction * velocity > 0 && direction * velocity <= goal.limits.velocity)
    .map((velocity) => buildGoalPlan(goal, velocity))
    .filter(isValid);
  if (best >= 0) {
    candidates.push(
      best === speeds.length - 1
        ? at(plans, best)
        : bisectHighestPeak(goal, {
            direction,
            slowSpeed: at(speeds, best),
            fastSpeed: at(speeds, best + 1),
          }),
    );
  }
  return candidates.length === 0 ? undefined : pickFastest(candidates);
}

function bisectHighestPeak(goal: AxisGoal, bracket: PeakBracket): CruisePlan {
  let low = bracket.slowSpeed;
  let high = bracket.fastSpeed;
  for (let step = 0; step < BISECTION_STEPS; step++) {
    const middle = 0.5 * (low + high);
    if (isValid(buildGoalPlan(goal, bracket.direction * middle))) {
      low = middle;
    } else {
      high = middle;
    }
  }
  return buildGoalPlan(goal, bracket.direction * low);
}

function isSettled(goal: AxisGoal): boolean {
  return (
    goal.targetVelocity === 0 &&
    goal.start.position === goal.target &&
    goal.start.velocity === 0 &&
    goal.start.acceleration === 0
  );
}

/** Returns the fastest phases from `state` to `target`, arriving at `targetVelocity`. */
export function planTimeOptimal(
  state: AxisState,
  target: number,
  limits: AxisLimits,
  targetVelocity = 0,
): JerkPhase[] {
  const goal = { start: state, target, targetVelocity, limits };
  if (isSettled(goal)) {
    return [];
  }
  const plans = [1, -1]
    .map((direction) => findFastestPlan(goal, direction))
    .filter((plan): plan is CruisePlan => plan !== undefined);
  if (plans.length === 0) {
    throw new Error('no jerk-limited profile reaches the target');
  }
  return convertPlanToPhases(pickFastest(plans));
}

/** Sampled plans whose peaks point one way, slowest first; the last is the fastest. */
interface DirectionalSearch {
  readonly direction: number;
  readonly speeds: Vector;
  readonly plans: CruisePlan[];
}

/** What one axis needs to hit any duration, computed once per segment. */
interface DurationSearch {
  readonly goal: AxisGoal;
  readonly settled: boolean;
  readonly directions: DirectionalSearch[];
}

function getFastestDuration(search: DurationSearch): number {
  if (search.settled) {
    return 0;
  }
  if (search.directions.length === 0) {
    throw new Error('no jerk-limited profile reaches the target');
  }
  return Math.min(
    ...search.directions.map((directional) =>
      getPlanDuration(at(directional.plans, directional.plans.length - 1)),
    ),
  );
}

function prepareDurationSearch(goal: AxisGoal): DurationSearch {
  if (isSettled(goal)) {
    return { goal, settled: true, directions: [] };
  }
  const directions: DirectionalSearch[] = [];
  for (const direction of [1, -1]) {
    const fastest = findFastestPlan(goal, direction);
    if (fastest === undefined) {
      continue;
    }
    const topSpeed = Math.abs(fastest.peakVelocity);
    const speeds = SPEED_FRACTIONS.map((fraction) => fraction * goal.limits.velocity).filter(
      (speed) => speed < topSpeed,
    );
    directions.push({
      direction,
      speeds: [...speeds, topSpeed],
      plans: [...speeds.map((speed) => buildGoalPlan(goal, direction * speed)), fastest],
    });
  }
  return { goal, settled: false, directions };
}

/**
 * Returns a function that plans the axis for exactly `duration`, or undefined.
 *
 * Finding the bracket is cheap and the bisection is not, so the caller bisects
 * only once every axis has a bracket.
 */
function findDurationSolver(
  search: DurationSearch,
  duration: number,
): (() => JerkPhase[]) | undefined {
  if (search.settled) {
    return () => (duration > 0 ? [{ duration, jerk: 0 }] : []);
  }
  for (const directional of search.directions) {
    const { speeds, plans } = directional;
    // The slowest axis asks for its own fastest duration, which the sampled
    // brackets below can miss by rounding.
    const fastest = at(plans, plans.length - 1);
    if (Math.abs(getPlanDuration(fastest) - duration) <= CRUISE_TOLERANCE * duration) {
      return () => padToDuration(convertPlanToPhases(fastest), duration);
    }
    for (let index = speeds.length - 1; index > 0; index--) {
      const fast = at(plans, index);
      const slow = at(plans, index - 1);
      if (
        isValid(fast) &&
        isValid(slow) &&
        getPlanDuration(fast) <= duration &&
        duration <= getPlanDuration(slow)
      ) {
        const bracket = {
          direction: directional.direction,
          slowSpeed: at(speeds, index - 1),
          fastSpeed: at(speeds, index),
        };
        return () => bisectDuration(search.goal, bracket, duration);
      }
    }
  }
  return undefined;
}

/** Returns phases that reach `target` at `targetVelocity` in exactly `duration`, or undefined. */
export function planWithDuration(
  state: AxisState,
  target: number,
  limits: AxisLimits,
  duration: number,
  targetVelocity = 0,
): JerkPhase[] | undefined {
  const search = prepareDurationSearch({ start: state, target, targetVelocity, limits });
  return findDurationSolver(search, duration)?.();
}

function bisectDuration(goal: AxisGoal, bracket: PeakBracket, duration: number): JerkPhase[] {
  let slow = bracket.slowSpeed;
  let fast = bracket.fastSpeed;
  for (let step = 0; step < BISECTION_STEPS; step++) {
    const middle = 0.5 * (slow + fast);
    const plan = buildGoalPlan(goal, bracket.direction * middle);
    if (isValid(plan) && getPlanDuration(plan) <= duration) {
      fast = middle;
    } else {
      slow = middle;
    }
  }
  return padToDuration(
    convertPlanToPhases(buildGoalPlan(goal, bracket.direction * fast)),
    duration,
  );
}

/** Returns the phases with a final zero-jerk span, so every axis ends at the same instant. */
function padToDuration(phases: JerkPhase[], duration: number): JerkPhase[] {
  const padding = duration - sumDurations(phases);
  return dropEmptyPhases([...phases, { duration: Math.max(padding, 0), jerk: 0 }]);
}

/**
 * Returns the synchronized motion of every axis to `targets`.
 *
 * Each axis arrives at its `targetVelocities` entry, or at rest, with zero
 * acceleration. Throws when the axes cannot be synchronized within
 * `maxAttempts` growths of the duration, or within `maxDuration` seconds.
 */
export function planSegment(
  startStates: AxisState[],
  targets: Vector,
  limits: AxisLimits[],
  targetVelocities?: Vector,
  maxAttempts = MAX_SYNCHRONIZATION_ATTEMPTS,
  maxDuration = Infinity,
): Segment {
  const endVelocities = targetVelocities ?? startStates.map(() => 0);
  const atRest = startStates.every((state) => state.velocity === 0 && state.acceleration === 0);
  if (atRest && endVelocities.every((velocity) => velocity === 0)) {
    return planStraightSegment(startStates, targets, limits);
  }
  const goals = startStates.map((start, axis) => ({
    start,
    target: at(targets, axis),
    targetVelocity: at(endVelocities, axis),
    limits: at(limits, axis),
  }));
  return planTimedSegment(goals, maxAttempts, maxDuration);
}

/** Returns rest-to-rest motion along the straight line, like Ruckig's phase synchronization. */
function planStraightSegment(
  startStates: AxisState[],
  targets: Vector,
  limits: AxisLimits[],
): Segment {
  const distances = startStates.map((state, axis) => at(targets, axis) - state.position);
  const moving = distances.flatMap((distance, axis) => (distance !== 0 ? [axis] : []));
  if (moving.length === 0) {
    return { startStates, phases: startStates.map(() => []), duration: 0 };
  }
  const scaled = (pick: (axisLimits: AxisLimits) => number): number =>
    Math.min(...moving.map((axis) => pick(at(limits, axis)) / Math.abs(at(distances, axis))));
  const lineLimits = {
    velocity: scaled((axisLimits) => axisLimits.velocity),
    acceleration: scaled((axisLimits) => axisLimits.acceleration),
    jerk: scaled((axisLimits) => axisLimits.jerk),
  };
  const linePhases = planTimeOptimal({ position: 0, velocity: 0, acceleration: 0 }, 1, lineLimits);
  return {
    startStates,
    phases: distances.map((distance) =>
      linePhases.map((phase) => ({ duration: phase.duration, jerk: phase.jerk * distance })),
    ),
    duration: sumDurations(linePhases),
  };
}

/** Returns motion in which every axis takes the slowest axis's time. */
function planTimedSegment(goals: AxisGoal[], maxAttempts: number, maxDuration: number): Segment {
  const searches = goals.map(prepareDurationSearch);
  let duration = Math.max(...searches.map(getFastestDuration));
  for (let attempt = 0; attempt < maxAttempts && duration <= maxDuration; attempt++) {
    const common = duration;
    const solvers = searches.map((search) => findDurationSolver(search, common));
    if (solvers.every((solver) => solver !== undefined)) {
      return {
        startStates: goals.map((goal) => goal.start),
        phases: solvers.map((solver) => solver()),
        duration,
      };
    }
    duration *= SYNCHRONIZATION_GROWTH;
  }
  throw new Error('the axes could not be synchronized');
}

function sampleAxis(start: AxisState, phases: readonly JerkPhase[], elapsed: number): AxisState {
  let current = start;
  let remaining = elapsed;
  for (const phase of phases) {
    if (remaining <= phase.duration) {
      return integratePhase(current, { duration: remaining, jerk: phase.jerk });
    }
    current = integratePhase(current, phase);
    remaining -= phase.duration;
  }
  return remaining > 0 ? integratePhase(current, { duration: remaining, jerk: 0 }) : current;
}

/** Segments played back to back. */
export class JerkLimitedTrajectory implements Trajectory {
  readonly duration: number;
  private readonly segmentStarts: Vector;

  constructor(readonly segments: Segment[]) {
    this.segmentStarts = computeCumulativeSum(segments.map((segment) => segment.duration));
    this.duration = at(this.segmentStarts, this.segmentStarts.length - 1);
  }

  /** Returns the time at which the motion reaches each waypoint. */
  get waypointTimes(): Vector {
    return [...this.segmentStarts];
  }

  sample(time: number): JointState {
    const clipped = Math.min(Math.max(time, 0), this.duration);
    const index = clamp(
      findIntervalIndex(this.segmentStarts, clipped),
      0,
      this.segments.length - 1,
    );
    const segment = at(this.segments, index);
    const elapsed = clipped - at(this.segmentStarts, index);
    const states = segment.startStates.map((start, axis) =>
      sampleAxis(start, at(segment.phases, axis), elapsed),
    );
    return {
      position: states.map((state) => state.position),
      velocity: states.map((state) => state.velocity),
      acceleration: states.map((state) => state.acceleration),
    };
  }
}

/**
 * Returns the joint velocity of TOPP-RA's motion at each waypoint.
 *
 * TOPP-RA follows the spline through the waypoints, so q'(s) sdot at each knot
 * respects the velocity limit and leaves room to stop at the last waypoint.
 */
export function computeWaypointVelocities(problem: Problem): Matrix {
  const result = new ReachabilityAnalysis(PASS_THROUGH_INTERVAL_COUNT).parameterize(problem);
  const { path, phaseProfile } = result;
  if (path === undefined || phaseProfile === undefined) {
    throw new Error('TOPP-RA returned no phase profile');
  }
  const knots = path.breakpoints;
  return knots.map((s, index) => {
    if (index === knots.length - 1) {
      return createFilled(path.dof, 0);
    }
    const speed = Math.sqrt(interpolate(phaseProfile.grid, phaseProfile.squaredSpeeds, s));
    return path.evaluate(s, 1).map((value) => value * speed);
  });
}

/** Returns the linear interpolation of (grid, values) at `x`, like numpy.interp. */
function interpolate(grid: Vector, values: Vector, x: number): number {
  const index = clamp(findIntervalIndex(grid, x), 0, grid.length - 2);
  const left = at(grid, index);
  const right = at(grid, index + 1);
  if (x <= left) {
    return at(values, index);
  }
  if (x >= right) {
    return at(values, index + 1);
  }
  const weight = (x - left) / (right - left);
  return at(values, index) + weight * (at(values, index + 1) - at(values, index));
}

/** A segment and the exact state it ends in, at a waypoint. */
interface PlannedSegment {
  readonly segment: Segment;
  readonly endStates: AxisState[];
}

function buildEndStates(target: Vector, velocity: Vector): AxisState[] {
  return target.map((position, axis) => ({
    position,
    velocity: at(velocity, axis),
    acceleration: 0,
  }));
}

/**
 * Returns the segment to `target`, passing it as fast as possible.
 *
 * The velocity is scaled down until the axes synchronize. TOPP-RA ignores jerk,
 * so some velocities force an axis to back up and return; a plan slower than
 * stopping at the waypoint is rejected for that reason.
 */
function planPassThroughSegment(
  states: AxisState[],
  target: Vector,
  velocity: Vector,
  limits: AxisLimits[],
): PlannedSegment {
  const stop = {
    segment: planSegment(states, target, limits),
    endStates: buildEndStates(target, createFilled(target.length, 0)),
  };
  if (velocity.every((value) => value === 0)) {
    return stop;
  }
  for (const scale of PASS_THROUGH_SCALES) {
    const endVelocity = velocity.map((value) => scale * value);
    try {
      const segment = planSegment(
        states,
        target,
        limits,
        endVelocity,
        PASS_THROUGH_ATTEMPTS,
        stop.segment.duration,
      );
      return { segment, endStates: buildEndStates(target, endVelocity) };
    } catch {
      continue;
    }
  }
  return stop;
}

/**
 * Jerk-limited motion through the raw problem waypoints.
 *
 * By default it stops at every waypoint, as the free Ruckig does. With
 * `passThrough`, each inner waypoint is crossed at TOPP-RA's velocity there,
 * or a fraction of it when the jerk limit cannot reach it.
 */
export class JerkLimitedWaypoints implements TimeParameterizer {
  readonly name: string;

  constructor(
    private readonly passThrough = false,
    private readonly defaultJerkRatio = 10,
  ) {
    this.name = passThrough ? 'Jerk-limited pass-through' : 'Jerk-limited (Ruckig-style)';
  }
  parameterize(problem: Problem): ParameterizationResult {
    const startTime = readClock();
    const { velocity, acceleration, jerk } = problem.limits;
    const axisLimits = velocity.map((axisVelocity, axis) => ({
      velocity: axisVelocity,
      acceleration: at(acceleration, axis),
      jerk: jerk === undefined ? this.defaultJerkRatio * at(acceleration, axis) : at(jerk, axis),
    }));
    const startVelocity = getStartVelocity(problem);
    const startAcceleration = getStartAcceleration(problem);
    let states: AxisState[] = at(problem.waypoints, 0).map((position, axis) => ({
      position,
      velocity: at(startVelocity, axis),
      acceleration: at(startAcceleration, axis),
    }));
    const velocities = this.passThrough
      ? computeWaypointVelocities(problem)
      : problem.waypoints.map((point) => createFilled(point.length, 0));
    const segments: Segment[] = [];
    problem.waypoints.slice(1).forEach((target, index) => {
      const planned = planPassThroughSegment(states, target, at(velocities, index + 1), axisLimits);
      segments.push(planned.segment);
      states = planned.endStates;
    });
    return {
      algorithm: this.name,
      trajectory: new JerkLimitedTrajectory(segments),
      computationTime: readClock() - startTime,
    };
  }
}
