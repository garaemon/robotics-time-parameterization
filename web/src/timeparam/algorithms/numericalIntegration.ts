/** Phase-plane numerical integration, ported from numerical_integration.py. */

import {
  buildControlLines,
  buildIntervalLines,
  COEFFICIENT_EPSILON,
  computeControlBound,
  computeFeasibleInterval,
  isEmpty,
  type ControlLines,
} from '../phasePlane';
import {
  getStartVelocity,
  readClock,
  resolvePath,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import { at, createFilled, type Vector } from '../vector';
import {
  buildProfileResult,
  computeInitialSquaredSpeed,
  discretizeProblem,
  type DiscretizedProblem,
} from './pathBased';

/** Relative slack when testing whether a curve has crossed the MVC. */
const MVC_TOLERANCE = 1e-7;

export class NumericalIntegration implements TimeParameterizer {
  readonly name = 'Numerical integration';

  constructor(private readonly intervalCount = 400) {}

  parameterize(problem: Problem): ParameterizationResult {
    const startTime = readClock();
    const discretized = discretizeProblem(resolvePath(problem), problem.limits, this.intervalCount);
    const initialValue = computeInitialSquaredSpeed(discretized.path, getStartVelocity(problem));
    const squaredSpeeds = integrateOptimalProfile(discretized, initialValue);
    return buildProfileResult(this.name, discretized, squaredSpeeds, readClock() - startTime);
  }
}

/** One curve: its values on the grid, Infinity where it is undefined. */
interface Curve {
  readonly startIndex: number;
  readonly values: number[];
}

function createCurve(size: number, startIndex: number, startValue: number): Curve {
  const values = createFilled(size, Infinity);
  values[startIndex] = startValue;
  return { startIndex, values };
}

/** Returns the lower envelope of all acceleration and deceleration curves. */
export function integrateOptimalProfile(discretized: DiscretizedProblem, initialValue = 0): Vector {
  const size = discretized.grid.length;
  const intervalLines = discretized.grid
    .slice(0, -1)
    .map((_, index) => buildIntervalLines(discretized.constraints, index));
  const ceiling = computeIntervalMvc(discretized, intervalLines);
  const onCurve = ceiling.flatMap((value, index) =>
    Number.isFinite(value) && value > 0 ? [index] : [],
  );
  const forward = [
    createCurve(size, 0, Math.min(initialValue, Math.max(at(ceiling, 0), 0))),
    ...onCurve.map((index) => createCurve(size, index, at(ceiling, index))),
  ];
  const backward = [
    createCurve(size, size - 1, 0),
    ...onCurve.map((index) => createCurve(size, index, at(ceiling, index))),
  ];
  integrateForward(discretized, intervalLines, ceiling, forward);
  integrateBackward(discretized, intervalLines, ceiling, backward);
  const envelope = ceiling.map((limit, index) =>
    Math.min(
      limit,
      ...forward.map((curve) => at(curve.values, index)),
      ...backward.map((curve) => at(curve.values, index)),
    ),
  );
  if (!envelope.every(Number.isFinite)) {
    throw new Error('no acceleration or deceleration curve covers the path');
  }
  return envelope;
}

function computeIntervalMvc(
  discretized: DiscretizedProblem,
  intervalLines: ControlLines[],
): Vector {
  const lastLines = buildControlLines(discretized.constraints, discretized.grid.length - 1);
  return [...intervalLines, lastLines].map((lines) => {
    const interval = computeFeasibleInterval(lines);
    return isEmpty(interval) ? -Infinity : interval.upper;
  });
}

function exceedsCeiling(value: number, ceiling: number): boolean {
  return value > ceiling + MVC_TOLERANCE * (1 + Math.abs(ceiling));
}

/** Fills maximum-acceleration curves in place; a curve ends where it crosses the MVC. */
function integrateForward(
  discretized: DiscretizedProblem,
  intervalLines: ControlLines[],
  ceiling: Vector,
  curves: Curve[],
): void {
  for (let index = 0; index < discretized.grid.length - 1; index++) {
    for (const curve of curves) {
      const current = at(curve.values, index);
      if (curve.startIndex > index || !Number.isFinite(current)) {
        continue;
      }
      const bound = computeControlBound(at(intervalLines, index), current);
      const next = current + 2 * at(discretized.steps, index) * bound.upper;
      const crossed = !bound.feasible || exceedsCeiling(next, at(ceiling, index + 1));
      curve.values[index + 1] = crossed ? Infinity : next;
    }
  }
}

/** Fills maximum-deceleration curves in place, integrated toward s = 0. */
function integrateBackward(
  discretized: DiscretizedProblem,
  intervalLines: ControlLines[],
  ceiling: Vector,
  curves: Curve[],
): void {
  for (let index = discretized.grid.length - 2; index >= 0; index--) {
    for (const curve of curves) {
      const next = at(curve.values, index + 1);
      if (curve.startIndex <= index || !Number.isFinite(next)) {
        continue;
      }
      const previous = computeLargestPredecessor(
        at(intervalLines, index),
        at(discretized.steps, index),
        next,
      );
      const crossed = !Number.isFinite(previous) || exceedsCeiling(previous, at(ceiling, index));
      curve.values[index] = crossed ? Infinity : previous;
    }
  }
}

/** Returns the largest x_i that reaches x_{i+1} with an admissible u, or Infinity. */
function computeLargestPredecessor(lines: ControlLines, step: number, nextValue: number): number {
  const inverse = 1 / (2 * step);
  const target = nextValue * inverse;
  let upperBound = Infinity;
  let lowerBound = -Infinity;
  const applyRow = (coefficient: number, rhs: number): void => {
    if (coefficient > COEFFICIENT_EPSILON) {
      upperBound = Math.min(upperBound, rhs / coefficient);
    } else if (coefficient < -COEFFICIENT_EPSILON) {
      lowerBound = Math.max(lowerBound, rhs / coefficient);
    }
  };
  // u >= offset + slope x  ->  (slope + inverse) x <= target - offset.
  lines.lowerSlopes.forEach((slope, k) =>
    applyRow(slope + inverse, target - at(lines.lowerOffsets, k)),
  );
  // u <= offset + slope x  ->  -(slope + inverse) x <= -(target - offset).
  lines.upperSlopes.forEach((slope, k) =>
    applyRow(-(slope + inverse), -(target - at(lines.upperOffsets, k))),
  );
  upperBound = Math.min(upperBound, lines.xMax);
  lowerBound = Math.max(lowerBound, lines.xMin);
  const tolerance = MVC_TOLERANCE * (1 + Math.abs(upperBound));
  return lowerBound <= upperBound + tolerance ? upperBound : Infinity;
}
