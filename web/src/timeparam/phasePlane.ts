/**
 * The discretized phase plane, ported from phase_plane.py.
 *
 * With x = sdot^2 and u = sddot, each constraint at a grid point reads
 * lower <= a u + b x <= upper, and 0 <= x <= xUpper.
 */

import type { GeometricPath } from './path';
import type { KinematicLimits } from './problem';
import { at, computeLinspace, type Matrix, type Vector } from './vector';

/** Rows with |a| below this value do not bound u. They bound x directly. */
export const COEFFICIENT_EPSILON = 1e-9;
/** Relative slack that absorbs floating-point error in feasibility tests. */
export const FEASIBILITY_TOLERANCE = 1e-9;

/** Linear constraints on (u, x) at every grid point; `left*` use derivatives from smaller s. */
export interface PathConstraints {
  readonly grid: Vector;
  readonly uCoefficients: Matrix;
  readonly xCoefficients: Matrix;
  readonly leftUCoefficients: Matrix;
  readonly leftXCoefficients: Matrix;
  readonly lower: Matrix;
  readonly upper: Matrix;
  readonly xUpper: Vector;
}

/** Bounds on u as affine functions of x: offsets[k] + slopes[k] x, with x in [xMin, xMax]. */
export interface ControlLines {
  readonly lowerOffsets: Vector;
  readonly lowerSlopes: Vector;
  readonly upperOffsets: Vector;
  readonly upperSlopes: Vector;
  readonly xMin: number;
  readonly xMax: number;
}

export interface ControlBound {
  readonly lower: number;
  readonly upper: number;
  readonly feasible: boolean;
}

/** A closed interval, empty when lower > upper. */
export interface Interval {
  readonly lower: number;
  readonly upper: number;
}

export const EMPTY_INTERVAL: Interval = { lower: Infinity, upper: -Infinity };

export function isEmpty(interval: Interval): boolean {
  return interval.lower > interval.upper;
}

/**
 * A blend arc at a sharp corner can be far shorter than a uniform interval.
 * With only one or two intervals, the constant-sddot steps cannot follow the
 * turning tangent, and integration drives sdot^2 below zero.
 */
export const MIN_PIECE_INTERVAL_COUNT = 8;

/**
 * Returns a uniform grid on [0, length] merged with the path breakpoints.
 *
 * A piece with fewer than `MIN_PIECE_INTERVAL_COUNT` uniform intervals gets that many of its own.
 */
export function buildPathGrid(path: GeometricPath, intervalCount: number): Vector {
  const uniform = computeLinspace(0, path.length, intervalCount + 1);
  const shortPieces = path.breakpoints.slice(1).flatMap((end, index) => {
    const start = at(path.breakpoints, index);
    const insideCount = uniform.filter((value) => value > start && value < end).length;
    return insideCount < MIN_PIECE_INTERVAL_COUNT - 1
      ? computeLinspace(start, end, MIN_PIECE_INTERVAL_COUNT + 1)
      : [];
  });
  const merged = [...new Set([...uniform, ...path.breakpoints, ...shortPieces])].sort(
    (left, right) => left - right,
  );
  const minimumSpacing = 1e-9 * Math.max(path.length, 1);
  const grid = merged.filter(
    (value, index) => index === 0 || value - at(merged, index - 1) > minimumSpacing,
  );
  grid[grid.length - 1] = path.length;
  return grid;
}

/** Returns joint velocity and acceleration limits as constraints on (u, x). */
export function buildKinematicConstraints(
  path: GeometricPath,
  limits: KinematicLimits,
  grid: Vector,
): PathConstraints {
  const first = grid.map((s) => path.evaluate(s, 1));
  const second = grid.map((s) => path.evaluate(s, 2));
  const leftGrid = grid.map((s) => Math.max(s - 1e-12 * Math.max(path.length, 1), 0));
  const bounds = grid.map(() => [...limits.acceleration]);
  return {
    grid,
    uCoefficients: first,
    xCoefficients: second,
    leftUCoefficients: leftGrid.map((s) => path.evaluate(s, 1)),
    leftXCoefficients: leftGrid.map((s) => path.evaluate(s, 2)),
    lower: bounds.map((row) => row.map((value) => -value)),
    upper: bounds,
    xUpper: first.map((tangent) =>
      Math.min(
        ...tangent.map((value, joint) => (at(limits.velocity, joint) / Math.abs(value)) ** 2),
      ),
    ),
  };
}

export function buildControlLines(constraints: PathConstraints, index: number): ControlLines {
  return convertRowsToLines(
    at(constraints.uCoefficients, index),
    at(constraints.xCoefficients, index),
    at(constraints.lower, index),
    at(constraints.upper, index),
    at(constraints.xUpper, index),
  );
}

/** Returns bounds on the constant u of interval [index, index + 1], enforced at both ends. */
export function buildIntervalLines(constraints: PathConstraints, index: number): ControlLines {
  const step = at(constraints.grid, index + 1) - at(constraints.grid, index);
  const nextA = at(constraints.leftUCoefficients, index + 1);
  const nextB = at(constraints.leftXCoefficients, index + 1);
  return convertRowsToLines(
    [
      ...at(constraints.uCoefficients, index),
      ...nextA.map((value, joint) => value + 2 * step * at(nextB, joint)),
    ],
    [...at(constraints.xCoefficients, index), ...nextB],
    [...at(constraints.lower, index), ...at(constraints.lower, index + 1)],
    [...at(constraints.upper, index), ...at(constraints.upper, index + 1)],
    at(constraints.xUpper, index),
  );
}

/** Returns the rows lower <= a u + b x <= upper as bounds on u. */
export function convertRowsToLines(
  a: Vector,
  b: Vector,
  lower: Vector,
  upper: Vector,
  xUpper: number,
): ControlLines {
  const lowerOffsets: number[] = [];
  const lowerSlopes: number[] = [];
  const upperOffsets: number[] = [];
  const upperSlopes: number[] = [];
  const freeRows: number[] = [];
  // Dividing a row by a < 0 swaps its lower and upper sides.
  for (const positive of [true, false]) {
    a.forEach((coefficient, row) => {
      const matches = positive
        ? coefficient > COEFFICIENT_EPSILON
        : coefficient < -COEFFICIENT_EPSILON;
      if (!matches) {
        return;
      }
      const slope = -at(b, row) / coefficient;
      lowerOffsets.push((positive ? at(lower, row) : at(upper, row)) / coefficient);
      upperOffsets.push((positive ? at(upper, row) : at(lower, row)) / coefficient);
      lowerSlopes.push(slope);
      upperSlopes.push(slope);
    });
  }
  a.forEach((coefficient, row) => {
    if (Math.abs(coefficient) <= COEFFICIENT_EPSILON) {
      freeRows.push(row);
    }
  });
  const range = computeXRangeWithoutControl(
    freeRows.map((row) => at(b, row)),
    freeRows.map((row) => at(lower, row)),
    freeRows.map((row) => at(upper, row)),
  );
  return {
    lowerOffsets,
    lowerSlopes,
    upperOffsets,
    upperSlopes,
    xMin: range.lower,
    xMax: Math.min(range.upper, xUpper),
  };
}

/** Returns the x in [0, inf) that satisfy lower <= b x <= upper for all rows. */
function computeXRangeWithoutControl(b: Vector, lower: Vector, upper: Vector): Interval {
  let xMin = 0;
  let xMax = Infinity;
  for (let row = 0; row < b.length; row++) {
    const coefficient = at(b, row);
    if (coefficient > COEFFICIENT_EPSILON) {
      xMin = Math.max(xMin, at(lower, row) / coefficient);
      xMax = Math.min(xMax, at(upper, row) / coefficient);
    } else if (coefficient < -COEFFICIENT_EPSILON) {
      xMin = Math.max(xMin, at(upper, row) / coefficient);
      xMax = Math.min(xMax, at(lower, row) / coefficient);
    } else if (at(lower, row) > 0 || at(upper, row) < 0) {
      return EMPTY_INTERVAL;
    }
  }
  return { lower: xMin, upper: xMax };
}

/** Returns the admissible u range at x. */
export function computeControlBound(lines: ControlLines, x: number): ControlBound {
  let lower = -Infinity;
  let upper = Infinity;
  for (let k = 0; k < lines.lowerOffsets.length; k++) {
    lower = Math.max(lower, at(lines.lowerOffsets, k) + at(lines.lowerSlopes, k) * x);
  }
  for (let k = 0; k < lines.upperOffsets.length; k++) {
    upper = Math.min(upper, at(lines.upperOffsets, k) + at(lines.upperSlopes, k) * x);
  }
  const slack = FEASIBILITY_TOLERANCE * (1 + Math.abs(lower) + Math.abs(upper));
  const xSlack = FEASIBILITY_TOLERANCE * (1 + Math.abs(x));
  return {
    lower,
    upper,
    feasible: lower <= upper + slack && x >= lines.xMin - xSlack && x <= lines.xMax + xSlack,
  };
}

/** Returns the x that admit at least one u: an exact two-variable LP. */
export function computeFeasibleInterval(lines: ControlLines): Interval {
  let lowerBound = lines.xMin;
  let upperBound = lines.xMax;
  for (let k = 0; k < lines.lowerSlopes.length; k++) {
    for (let l = 0; l < lines.upperSlopes.length; l++) {
      const slopeGap = at(lines.lowerSlopes, k) - at(lines.upperSlopes, l);
      const offsetGap = at(lines.upperOffsets, l) - at(lines.lowerOffsets, k);
      if (Math.abs(slopeGap) <= COEFFICIENT_EPSILON) {
        if (offsetGap < -FEASIBILITY_TOLERANCE * (1 + Math.abs(offsetGap))) {
          return EMPTY_INTERVAL;
        }
      } else if (slopeGap > 0) {
        upperBound = Math.min(upperBound, offsetGap / slopeGap);
      } else {
        lowerBound = Math.max(lowerBound, offsetGap / slopeGap);
      }
    }
  }
  return { lower: lowerBound, upper: upperBound };
}

/** Returns `lines` plus the rows that force x + 2 step u into `target`. */
export function addTargetInterval(
  lines: ControlLines,
  step: number,
  target: Interval,
): ControlLines {
  return {
    ...lines,
    lowerOffsets: [...lines.lowerOffsets, target.lower / (2 * step)],
    lowerSlopes: [...lines.lowerSlopes, -1 / (2 * step)],
    upperOffsets: [...lines.upperOffsets, target.upper / (2 * step)],
    upperSlopes: [...lines.upperSlopes, -1 / (2 * step)],
  };
}

/** Returns the largest admissible x at each grid point, -inf where none is. */
export function computeMaximumVelocityCurve(constraints: PathConstraints): Vector {
  return constraints.grid.map((_, index) => {
    const interval = computeFeasibleInterval(buildControlLines(constraints, index));
    return isEmpty(interval) ? -Infinity : interval.upper;
  });
}
