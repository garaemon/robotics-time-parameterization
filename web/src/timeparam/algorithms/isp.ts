/** ISP from MoveIt (Ken Anderson, 2017), ported from isp.py. */

import {
  getStartVelocity,
  readClock,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import { at, computeCumulativeSum, createFilled, type Matrix, type Vector } from '../vector';
import {
  buildWaypointResult,
  computeVelocityLimitedDurations,
  sampleProblemWaypoints,
  type TimedWaypoints,
} from './waypoints';

/**
 * The stretch loop stops once sqrt(acceleration / limit) is at most this factor,
 * so the acceleration may still be about 2% over its limit; the final uniform
 * scaling removes that excess.
 */
const CONVERGENCE_FACTOR = 1.01;
/** Each stretch applies 1/16 of the factor that the acceleration asks for. */
const STRETCH_DAMPING = 16;
/**
 * Guards the browser against a loop that never converges. MoveIt has no cap;
 * a search over 41,701 inputs needed at most 1,624 iterations.
 */
const MAX_STRETCH_ITERATIONS = 100_000;

interface SplineDerivatives {
  readonly velocities: Vector;
  readonly accelerations: Vector;
}

/** ISP with MoveIt's default `add_points`. The spline starts at the problem's velocity. */
export class IterativeSplineParameterization implements TimeParameterizer {
  readonly name = 'ISP';

  constructor(private readonly sampleCount = 50) {}

  parameterize(problem: Problem): ParameterizationResult {
    const startTime = readClock();
    const positions = insertEndNeighbors(sampleProblemWaypoints(problem, this.sampleCount));
    const timed = computeSplineTiming(
      positions,
      problem.limits.velocity,
      problem.limits.acceleration,
      getStartVelocity(problem),
    );
    return buildWaypointResult(this.name, timed, readClock() - startTime);
  }
}

function interpolate(left: Vector, right: Vector, leftWeight: number, rightWeight: number): Vector {
  return left.map((value, joint) => leftWeight * value + rightWeight * at(right, joint));
}

/** Returns the waypoints with a point 10% of the way into each end segment. */
function insertEndNeighbors(positions: Matrix): Matrix {
  const count = positions.length;
  return [
    at(positions, 0),
    interpolate(at(positions, 0), at(positions, 1), 0.9, 0.1),
    ...positions.slice(1, -1),
    interpolate(at(positions, count - 2), at(positions, count - 1), 0.1, 0.9),
    at(positions, count - 1),
  ];
}

function computeSplineTiming(
  positions: Matrix,
  velocityLimits: Vector,
  accelerationLimits: Vector,
  startVelocities: Vector,
): TimedWaypoints {
  const dof = startVelocities.length;
  let durations = computeVelocityLimitedDurations(positions, velocityLimits).map(
    (duration) => duration + Number.EPSILON,
  );
  for (let iteration = 0; iteration < MAX_STRETCH_ITERATIONS; iteration++) {
    const jointPositions = Array.from({ length: dof }, (_, joint) =>
      adjustEndNeighbors(
        positions.map((point) => at(point, joint)),
        durations,
        at(startVelocities, joint),
      ),
    );
    const stretch = computeStretchFactors(
      jointPositions,
      durations,
      accelerationLimits,
      startVelocities,
    );
    if (stretch === undefined) {
      const adjusted = positions.map((_, index) =>
        jointPositions.map((column) => at(column, index)),
      );
      return applyGlobalAdjustment(
        adjusted,
        durations,
        velocityLimits,
        accelerationLimits,
        startVelocities,
      );
    }
    const current = durations;
    durations = current.map((duration, index) => duration * at(stretch, index));
  }
  throw new Error('ISP did not converge');
}

function computeStretchFactors(
  jointPositions: Matrix,
  durations: Vector,
  accelerationLimits: Vector,
  startVelocities: Vector,
): Vector | undefined {
  const factors = createFilled(durations.length, 1);
  let converged = true;
  jointPositions.forEach((positions, joint) => {
    const spline = fitClampedCubicSpline(positions, durations, at(startVelocities, joint), 0);
    const excess = spline.accelerations.map((value) =>
      Math.sqrt(Math.max(Math.abs(value) / at(accelerationLimits, joint), 1)),
    );
    converged = converged && excess.every((value) => value <= CONVERGENCE_FACTOR);
    const damped = excess.map((value) => (value - 1) / STRETCH_DAMPING + 1);
    for (let index = 0; index < factors.length; index++) {
      factors[index] = Math.max(at(factors, index), at(damped, index), at(damped, index + 1));
    }
  });
  return converged ? undefined : factors;
}

/** Scales all durations uniformly so knot velocities and accelerations fit. */
function applyGlobalAdjustment(
  positions: Matrix,
  durations: Vector,
  velocityLimits: Vector,
  accelerationLimits: Vector,
  startVelocities: Vector,
): TimedWaypoints {
  const dof = startVelocities.length;
  const column = (joint: number): Vector => positions.map((point) => at(point, joint));
  const splines = Array.from({ length: dof }, (_, joint) =>
    fitClampedCubicSpline(column(joint), durations, at(startVelocities, joint), 0),
  );
  // The clamped end velocities do not scale with time.
  const velocityRatio = Math.max(
    ...splines.map(
      (spline, joint) =>
        Math.max(0, ...spline.velocities.slice(1, -1).map(Math.abs)) / at(velocityLimits, joint),
    ),
  );
  const accelerationRatio = Math.max(
    ...splines.map(
      (spline, joint) =>
        Math.max(...spline.accelerations.map(Math.abs)) / at(accelerationLimits, joint),
    ),
  );
  const scale = Math.max(1, velocityRatio, Math.sqrt(accelerationRatio));
  const scaledDurations = durations.map((duration) => duration * scale);
  const finalSplines = Array.from({ length: dof }, (_, joint) =>
    fitClampedCubicSpline(column(joint), scaledDurations, at(startVelocities, joint), 0),
  );
  return {
    times: computeCumulativeSum(scaledDurations),
    positions,
    velocities: positions.map((_, index) =>
      finalSplines.map((spline) => at(spline.velocities, index)),
    ),
    accelerations: positions.map((_, index) =>
      finalSplines.map((spline) => at(spline.accelerations, index)),
    ),
  };
}

/** Returns knot velocities and accelerations of the clamped cubic spline (Thomas algorithm). */
export function fitClampedCubicSpline(
  positions: Vector,
  durations: Vector,
  startVelocity: number,
  endVelocity: number,
): SplineDerivatives {
  const count = positions.length;
  const slopes = durations.map(
    (duration, index) => (at(positions, index + 1) - at(positions, index)) / duration,
  );
  const sweep = createFilled(count, 0);
  const rhs = createFilled(count, 0);
  sweep[0] = 0.5;
  rhs[0] = (3 * (at(slopes, 0) - startVelocity)) / at(durations, 0);
  for (let index = 1; index < count - 1; index++) {
    const span = at(durations, index - 1) + at(durations, index);
    const weight = at(durations, index - 1) / span;
    const denominator = 2 - weight * at(sweep, index - 1);
    sweep[index] = (1 - weight) / denominator;
    const raw = (6 * (at(slopes, index) - at(slopes, index - 1))) / span;
    rhs[index] = (raw - weight * at(rhs, index - 1)) / denominator;
  }
  const lastDuration = at(durations, durations.length - 1);
  const lastDenominator = lastDuration * (2 - at(sweep, count - 2));
  rhs[count - 1] =
    (6 * (endVelocity - at(slopes, slopes.length - 1)) - lastDuration * at(rhs, count - 2)) /
    lastDenominator;
  const accelerations = createFilled(count, 0);
  accelerations[count - 1] = at(rhs, count - 1);
  for (let index = count - 2; index >= 0; index--) {
    accelerations[index] = at(rhs, index) - at(sweep, index) * at(accelerations, index + 1);
  }
  const velocities = createFilled(count, 0);
  velocities[0] = startVelocity;
  for (let index = 1; index < count - 1; index++) {
    velocities[index] =
      at(slopes, index) -
      ((2 * at(accelerations, index) + at(accelerations, index + 1)) * at(durations, index)) / 6;
  }
  velocities[count - 1] = endVelocity;
  return { velocities, accelerations };
}

/** Moves the 2nd and 2nd-last points so the spline acceleration is zero at both ends. */
function adjustEndNeighbors(positions: Vector, durations: Vector, startVelocity: number): Vector {
  const count = positions.length;
  const low = [...positions];
  low[1] = at(low, 0);
  low[count - 2] = at(low, count - 3);
  const lowSpline = fitClampedCubicSpline(low, durations, startVelocity, 0);
  const high = [...positions];
  high[1] = at(high, 2);
  high[count - 2] = at(high, count - 1);
  const highSpline = fitClampedCubicSpline(high, durations, startVelocity, 0);
  const adjusted = [...high];
  const lowStart = at(lowSpline.accelerations, 0);
  const lowEnd = at(lowSpline.accelerations, count - 1);
  const startGap = at(highSpline.accelerations, 0) - lowStart;
  const endGap = at(highSpline.accelerations, count - 1) - lowEnd;
  if (startGap !== 0) {
    adjusted[1] = at(adjusted, 0) + ((at(adjusted, 2) - at(adjusted, 0)) / startGap) * -lowStart;
  }
  if (endGap !== 0) {
    adjusted[count - 2] =
      at(adjusted, count - 3) +
      ((at(adjusted, count - 1) - at(adjusted, count - 3)) / endGap) * -lowEnd;
  }
  return adjusted;
}
