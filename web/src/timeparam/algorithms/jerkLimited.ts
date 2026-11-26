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
import { at, clamp, computeCumulativeSum, findIntervalIndex, type Vector } from '../vector';

/** Peak speeds tried before bisection, as fractions of the velocity limit. */
const SPEED_FRACTIONS: readonly number[] = [
  ...[9, 8, 7, 6, 5, 4, 3, 2].map((exponent) => 10 ** -exponent),
  ...Array.from({ length: 64 }, (_, index) => (index + 1) / 64),
];
const BISECTION_STEPS = 80;
/** Relative slack on a negative cruise time caused by rounding. */
const CRUISE_TOLERANCE = 1e-12;
const SYNCHRONIZATION_GROWTH = 1.01;
const MAX_SYNCHRONIZATION_ATTEMPTS = 200;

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

function buildCruisePlan(
  state: AxisState,
  target: number,
  peakVelocity: number,
  limits: AxisLimits,
): CruisePlan {
  const reach = planVelocityChange(state.velocity, state.acceleration, peakVelocity, limits);
  const reached = integratePhases(state, reach);
  const brake = planVelocityChange(peakVelocity, 0, 0, limits);
  const braked = integratePhases({ position: 0, velocity: peakVelocity, acceleration: 0 }, brake);
  return { peakVelocity, reach, brake, remaining: target - reached.position - braked.position };
}

function findFastestPlan(
  state: AxisState,
  target: number,
  limits: AxisLimits,
  direction: number,
): CruisePlan | undefined {
  const speeds = SPEED_FRACTIONS.map((fraction) => fraction * limits.velocity);
  const plans = speeds.map((speed) => buildCruisePlan(state, target, direction * speed, limits));
  let best = -1;
  plans.forEach((plan, index) => {
    if (isValid(plan)) {
      best = index;
    }
  });
  if (best < 0) {
    return undefined;
  }
  if (best === speeds.length - 1) {
    return at(plans, best);
  }
  let low = at(speeds, best);
  let high = at(speeds, best + 1);
  for (let step = 0; step < BISECTION_STEPS; step++) {
    const middle = 0.5 * (low + high);
    if (isValid(buildCruisePlan(state, target, direction * middle, limits))) {
      low = middle;
    } else {
      high = middle;
    }
  }
  return buildCruisePlan(state, target, direction * low, limits);
}

function isSettled(state: AxisState, target: number): boolean {
  return state.position === target && state.velocity === 0 && state.acceleration === 0;
}

/** Returns the fastest phases from `state` to rest at `target`. */
export function planTimeOptimal(state: AxisState, target: number, limits: AxisLimits): JerkPhase[] {
  if (isSettled(state, target)) {
    return [];
  }
  const plans = [1, -1]
    .map((direction) => findFastestPlan(state, target, limits, direction))
    .filter((plan): plan is CruisePlan => plan !== undefined);
  if (plans.length === 0) {
    throw new Error('no jerk-limited profile reaches the target');
  }
  // Python's min() keeps the first of equal durations.
  const best = plans.reduce((chosen, plan) =>
    getPlanDuration(plan) < getPlanDuration(chosen) ? plan : chosen,
  );
  return convertPlanToPhases(best);
}

/** Returns phases that reach rest at `target` in exactly `duration`, or undefined. */
export function planWithDuration(
  state: AxisState,
  target: number,
  limits: AxisLimits,
  duration: number,
): JerkPhase[] | undefined {
  if (isSettled(state, target)) {
    return duration > 0 ? [{ duration, jerk: 0 }] : [];
  }
  for (const direction of [1, -1]) {
    const fastest = findFastestPlan(state, target, limits, direction);
    if (fastest === undefined) {
      continue;
    }
    const topSpeed = Math.abs(fastest.peakVelocity);
    const speeds = [
      ...SPEED_FRACTIONS.map((fraction) => fraction * limits.velocity).filter(
        (speed) => speed < topSpeed,
      ),
      topSpeed,
    ];
    const plans = speeds.map((speed) => buildCruisePlan(state, target, direction * speed, limits));
    for (let index = speeds.length - 1; index > 0; index--) {
      const fast = at(plans, index);
      const slow = at(plans, index - 1);
      if (!(isValid(fast) && isValid(slow))) {
        continue;
      }
      if (getPlanDuration(fast) <= duration && duration <= getPlanDuration(slow)) {
        return bisectDuration(
          state,
          target,
          limits,
          direction,
          at(speeds, index - 1),
          at(speeds, index),
          duration,
        );
      }
    }
  }
  return undefined;
}

function bisectDuration(
  state: AxisState,
  target: number,
  limits: AxisLimits,
  direction: number,
  slowSpeed: number,
  fastSpeed: number,
  duration: number,
): JerkPhase[] {
  let slow = slowSpeed;
  let fast = fastSpeed;
  for (let step = 0; step < BISECTION_STEPS; step++) {
    const middle = 0.5 * (slow + fast);
    const plan = buildCruisePlan(state, target, direction * middle, limits);
    if (isValid(plan) && getPlanDuration(plan) <= duration) {
      fast = middle;
    } else {
      slow = middle;
    }
  }
  const phases = convertPlanToPhases(buildCruisePlan(state, target, direction * fast, limits));
  // A final hold at rest makes every axis end at the same instant.
  const padding = duration - sumDurations(phases);
  return dropEmptyPhases([...phases, { duration: Math.max(padding, 0), jerk: 0 }]);
}

/** Returns the synchronized motion of every axis to rest at `targets`. */
export function planSegment(
  startStates: AxisState[],
  targets: Vector,
  limits: AxisLimits[],
): Segment {
  const atRest = startStates.every((state) => state.velocity === 0 && state.acceleration === 0);
  return atRest
    ? planStraightSegment(startStates, targets, limits)
    : planTimedSegment(startStates, targets, limits);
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
function planTimedSegment(
  startStates: AxisState[],
  targets: Vector,
  limits: AxisLimits[],
): Segment {
  let duration = Math.max(
    ...startStates.map((state, axis) =>
      sumDurations(planTimeOptimal(state, at(targets, axis), at(limits, axis))),
    ),
  );
  for (let attempt = 0; attempt < MAX_SYNCHRONIZATION_ATTEMPTS; attempt++) {
    const common = duration;
    const phases = startStates.map((state, axis) =>
      planWithDuration(state, at(targets, axis), at(limits, axis), common),
    );
    if (phases.every((axisPhases) => axisPhases !== undefined)) {
      return { startStates, phases: phases.map((axisPhases) => axisPhases ?? []), duration };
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

/** Stop-and-go jerk-limited motion through the raw problem waypoints. */
export class JerkLimitedWaypoints implements TimeParameterizer {
  readonly name = 'Jerk-limited (Ruckig-style)';

  constructor(private readonly defaultJerkRatio = 10) {}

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
    const segments: Segment[] = [];
    for (const target of problem.waypoints.slice(1)) {
      segments.push(planSegment(states, target, axisLimits));
      states = target.map((position) => ({ position, velocity: 0, acceleration: 0 }));
    }
    return {
      algorithm: this.name,
      trajectory: new JerkLimitedTrajectory(segments),
      computationTime: readClock() - startTime,
    };
  }
}
