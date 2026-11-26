/** IPTP from MoveIt, ported from iptp.py. */

import {
  readClock,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import { at, computeCumulativeSum, type Matrix, type Vector } from '../vector';
import {
  buildWaypointResult,
  computeVelocityLimitedDurations,
  sampleProblemWaypoints,
  type TimedWaypoints,
} from './waypoints';

/** MoveIt accepts accelerations up to this much above the limit (rad/s^2). */
const ROUNDING_THRESHOLD = 0.01;
/** findT1 and findT2 stretch an interval by this factor per step. */
const STRETCH_FACTOR = 1.01;

/** IPTP with MoveIt's defaults. It assumes a rest start, as MoveIt's does. */
export class IterativeParabolicTimeParameterization implements TimeParameterizer {
  readonly name = 'IPTP';

  constructor(
    private readonly sampleCount = 50,
    private readonly maxIterations = 100,
    private readonly maxTimeChange = 0.01,
  ) {}

  parameterize(problem: Problem): ParameterizationResult {
    const startTime = readClock();
    const positions = sampleProblemWaypoints(problem, this.sampleCount);
    const durations = computeVelocityLimitedDurations(positions, problem.limits.velocity);
    stretchForAcceleration(
      positions,
      durations,
      problem.limits.acceleration,
      this.maxIterations,
      this.maxTimeChange,
    );
    const timed = computeWaypointStates(positions, durations);
    return buildWaypointResult(this.name, timed, readClock() - startTime);
  }
}

/** Lengthens `durations` in place until finite-difference accelerations fit. */
function stretchForAcceleration(
  positions: Matrix,
  durations: Vector,
  accelerationLimits: Vector,
  maxIterations: number,
  maxTimeChange: number,
): void {
  const pointCount = positions.length;
  for (let iteration = 0; iteration < maxIterations; iteration++) {
    let updateCount = 0;
    for (let joint = 0; joint < at(positions, 0).length; joint++) {
      const jointPositions = positions.map((point) => at(point, joint));
      for (const backwards of [false, true]) {
        for (let offset = 0; offset < pointCount - 1; offset++) {
          const index = backwards ? pointCount - 1 - offset : offset;
          updateCount += relaxWaypoint(
            jointPositions,
            durations,
            index,
            backwards,
            at(accelerationLimits, joint),
            maxTimeChange,
          );
        }
      }
    }
    if (updateCount === 0) {
      break;
    }
  }
}

/** Lengthens one segment next to waypoint `index`; returns 1 when it changed. */
function relaxWaypoint(
  jointPositions: Vector,
  durations: Vector,
  index: number,
  backwards: boolean,
  accelerationLimit: number,
  maxTimeChange: number,
): number {
  const last = jointPositions.length - 1;
  const previousIndex = index > 0 ? index - 1 : index + 1;
  const nextIndex = index < last ? index + 1 : index - 1;
  const before = at(jointPositions, index) - at(jointPositions, previousIndex);
  const after = at(jointPositions, nextIndex) - at(jointPositions, index);
  const beforeDuration = index > 0 ? at(durations, index - 1) : at(durations, index);
  const afterDuration = index < last ? at(durations, index) : at(durations, index - 1);
  if (beforeDuration === 0 || afterDuration === 0) {
    return 0;
  }
  const acceleration = computeFiniteDifferenceAcceleration(
    before,
    after,
    beforeDuration,
    afterDuration,
  );
  if (Math.abs(acceleration) <= accelerationLimit + ROUNDING_THRESHOLD) {
    return 0;
  }
  if (!backwards) {
    durations[index] = Math.min(
      afterDuration + maxTimeChange,
      findStretchedDuration(before, after, beforeDuration, afterDuration, accelerationLimit, false),
    );
  } else {
    durations[index - 1] = Math.min(
      beforeDuration + maxTimeChange,
      findStretchedDuration(before, after, beforeDuration, afterDuration, accelerationLimit, true),
    );
  }
  return 1;
}

function computeFiniteDifferenceAcceleration(
  before: number,
  after: number,
  beforeDuration: number,
  afterDuration: number,
): number {
  return (2 * (after / afterDuration - before / beforeDuration)) / (beforeDuration + afterDuration);
}

/** Multiplies one duration by 1.01 until the acceleration fits (findT1 / findT2). */
function findStretchedDuration(
  before: number,
  after: number,
  beforeDuration: number,
  afterDuration: number,
  accelerationLimit: number,
  stretchBefore: boolean,
): number {
  let stretchedBefore = beforeDuration;
  let stretchedAfter = afterDuration;
  while (
    Math.abs(computeFiniteDifferenceAcceleration(before, after, stretchedBefore, stretchedAfter)) >
    accelerationLimit
  ) {
    if (stretchBefore) {
      stretchedBefore *= STRETCH_FACTOR;
    } else {
      stretchedAfter *= STRETCH_FACTOR;
    }
  }
  return stretchBefore ? stretchedBefore : stretchedAfter;
}

/** Returns each waypoint's time, mean velocity, and acceleration (updateTrajectory). */
function computeWaypointStates(positions: Matrix, durations: Vector): TimedWaypoints {
  const padded = [at(positions, 1), ...positions, at(positions, positions.length - 2)];
  const paddedDurations = [at(durations, 0), ...durations, at(durations, durations.length - 1)];
  const velocities: number[][] = [];
  const accelerations: number[][] = [];
  positions.forEach((point, index) => {
    const beforeDuration = at(paddedDurations, index);
    const afterDuration = at(paddedDurations, index + 1);
    const beforeVelocities = point.map(
      (value, joint) => (value - at(at(padded, index), joint)) / beforeDuration,
    );
    const afterVelocities = point.map(
      (value, joint) => (at(at(padded, index + 2), joint) - value) / afterDuration,
    );
    velocities.push(
      beforeVelocities.map((value, joint) => 0.5 * (value + at(afterVelocities, joint))),
    );
    accelerations.push(
      beforeVelocities.map(
        (value, joint) =>
          (2 * (at(afterVelocities, joint) - value)) / (beforeDuration + afterDuration),
      ),
    );
  });
  return { times: computeCumulativeSum(durations), positions, velocities, accelerations };
}
