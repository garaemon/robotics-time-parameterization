/** Geometric paths q(s), ported from src/timeparam/path.py. */

import {
  at,
  computeCumulativeSum,
  computeDot,
  computeNorm,
  createFilled,
  findIntervalIndex,
  scaleVector,
  solveTridiagonal,
  subtractVectors,
  type Matrix,
  type Vector,
} from './vector';

/** Below this length or angle, a segment or a corner is treated as degenerate. */
export const GEOMETRY_EPSILON = 1e-9;

export type DerivativeOrder = 0 | 1 | 2 | 3;

/** A curve q(s) in joint space for s in [0, length]. */
export interface GeometricPath {
  readonly dof: number;
  readonly length: number;
  /** Sorted s values, including 0 and length, where q'' may jump. */
  readonly breakpoints: Vector;
  evaluate(s: number, order: DerivativeOrder): Vector;
}

/**
 * A cubic spline through the waypoints, parameterized by cumulative chord length.
 *
 * The spline is natural (q'' = 0) at both ends, unless `startTangent` fixes q'(0).
 * Matches scipy's CubicSpline with the same boundary conditions.
 */
export class SplinePath implements GeometricPath {
  readonly dof: number;
  readonly length: number;
  private readonly knots: Vector;
  private readonly waypoints: Matrix;
  /** secondDerivatives[k][j] is q_j'' at knot k. */
  private readonly secondDerivatives: Matrix;

  constructor(waypoints: Matrix, startTangent?: Vector) {
    if (waypoints.length < 2) {
      throw new Error('waypoints must have at least 2 rows');
    }
    const chordLengths = waypoints
      .slice(1)
      .map((point, index) => computeNorm(subtractVectors(point, at(waypoints, index))));
    if (chordLengths.some((chord) => chord < GEOMETRY_EPSILON)) {
      throw new Error('consecutive waypoints must be distinct');
    }
    this.waypoints = waypoints;
    this.dof = at(waypoints, 0).length;
    this.knots = computeCumulativeSum(chordLengths);
    this.length = at(this.knots, this.knots.length - 1);
    const columns = Array.from({ length: this.dof }, (_, joint) =>
      solveSecondDerivatives(
        this.knots,
        waypoints.map((point) => at(point, joint)),
        startTangent === undefined ? undefined : at(startTangent, joint),
      ),
    );
    this.secondDerivatives = this.knots.map((_, knot) => columns.map((column) => at(column, knot)));
  }

  get breakpoints(): Vector {
    return [...this.knots];
  }

  evaluate(s: number, order: DerivativeOrder): Vector {
    const index = Math.min(Math.max(findIntervalIndex(this.knots, s), 0), this.knots.length - 2);
    const start = at(this.knots, index);
    const width = at(this.knots, index + 1) - start;
    const before = s - start;
    const after = at(this.knots, index + 1) - s;
    const startPoint = at(this.waypoints, index);
    const endPoint = at(this.waypoints, index + 1);
    const startCurvature = at(this.secondDerivatives, index);
    const endCurvature = at(this.secondDerivatives, index + 1);
    return startPoint.map((startValue, joint) => {
      const m0 = at(startCurvature, joint);
      const m1 = at(endCurvature, joint);
      const endValue = at(endPoint, joint);
      const startWeight = startValue / width - (m0 * width) / 6;
      const endWeight = endValue / width - (m1 * width) / 6;
      if (order === 0) {
        return (
          (m0 * after ** 3) / (6 * width) +
          (m1 * before ** 3) / (6 * width) +
          startWeight * after +
          endWeight * before
        );
      }
      if (order === 1) {
        return (
          (-m0 * after ** 2) / (2 * width) +
          (m1 * before ** 2) / (2 * width) -
          startWeight +
          endWeight
        );
      }
      if (order === 2) {
        return (m0 * after) / width + (m1 * before) / width;
      }
      return (m1 - m0) / width;
    });
  }
}

/** Returns q'' at each knot of a 1-D cubic spline with q''(end) = 0. */
function solveSecondDerivatives(knots: Vector, values: Vector, startSlope?: number): Vector {
  const count = knots.length;
  const widths = knots.slice(1).map((knot, index) => knot - at(knots, index));
  const slopes = widths.map((width, index) => (at(values, index + 1) - at(values, index)) / width);
  const lower = createFilled(count, 0);
  const diagonal = createFilled(count, 1);
  const upper = createFilled(count, 0);
  const rhs = createFilled(count, 0);
  if (startSlope !== undefined) {
    diagonal[0] = 2 * at(widths, 0);
    upper[0] = at(widths, 0);
    rhs[0] = 6 * (at(slopes, 0) - startSlope);
  }
  for (let knot = 1; knot < count - 1; knot++) {
    lower[knot] = at(widths, knot - 1);
    diagonal[knot] = 2 * (at(widths, knot - 1) + at(widths, knot));
    upper[knot] = at(widths, knot);
    rhs[knot] = 6 * (at(slopes, knot) - at(slopes, knot - 1));
  }
  return solveTridiagonal(lower, diagonal, upper, rhs);
}

interface PathSegment {
  readonly length: number;
  evaluate(localS: number, order: DerivativeOrder): Vector;
}

class LinearSegment implements PathSegment {
  constructor(
    private readonly start: Vector,
    private readonly direction: Vector,
    readonly length: number,
  ) {}

  evaluate(localS: number, order: DerivativeOrder): Vector {
    if (order === 0) {
      return this.start.map((value, joint) => value + localS * at(this.direction, joint));
    }
    if (order === 1) {
      return [...this.direction];
    }
    return createFilled(this.start.length, 0);
  }
}

/** A unit-speed circular arc: center + radius (x cos(phi) + y sin(phi)), phi = s / radius. */
class ArcSegment implements PathSegment {
  constructor(
    private readonly center: Vector,
    private readonly xAxis: Vector,
    private readonly yAxis: Vector,
    private readonly radius: number,
    readonly length: number,
  ) {}

  evaluate(localS: number, order: DerivativeOrder): Vector {
    const angle = localS / this.radius;
    const cosine = Math.cos(angle);
    const sine = Math.sin(angle);
    return this.center.map((centerValue, joint) => {
      const x = at(this.xAxis, joint);
      const y = at(this.yAxis, joint);
      if (order === 0) {
        return centerValue + this.radius * (cosine * x + sine * y);
      }
      if (order === 1) {
        return -sine * x + cosine * y;
      }
      if (order === 2) {
        return -(cosine * x + sine * y) / this.radius;
      }
      return (sine * x - cosine * y) / this.radius ** 2;
    });
  }
}

function normalize(vector: Vector): Vector {
  return scaleVector(vector, 1 / computeNorm(vector));
}

/** Returns the blend arc of Kunz and Stilman (2012) for one corner, or undefined. */
function buildCornerArc(
  start: Vector,
  corner: Vector,
  end: Vector,
  maxDeviation: number,
): ArcSegment | undefined {
  const startDirection = normalize(subtractVectors(corner, start));
  const endDirection = normalize(subtractVectors(end, corner));
  const cosine = Math.min(Math.max(computeDot(startDirection, endDirection), -1), 1);
  if (cosine > 1 - GEOMETRY_EPSILON) {
    return undefined;
  }
  if (cosine < -1 + GEOMETRY_EPSILON) {
    throw new Error('a 180 degree turn cannot be blended');
  }
  const angle = Math.acos(cosine);
  const distance = Math.min(
    computeNorm(subtractVectors(start, corner)),
    computeNorm(subtractVectors(end, corner)),
    (maxDeviation * Math.sin(0.5 * angle)) / (1 - Math.cos(0.5 * angle)),
  );
  const radius = distance / Math.tan(0.5 * angle);
  const bisector = normalize(subtractVectors(endDirection, startDirection));
  const center = corner.map(
    (value, joint) => value + (at(bisector, joint) * radius) / Math.cos(0.5 * angle),
  );
  const arcStart = corner.map((value, joint) => value - distance * at(startDirection, joint));
  return new ArcSegment(
    center,
    normalize(subtractVectors(arcStart, center)),
    startDirection,
    radius,
    angle * radius,
  );
}

function buildLinearSegment(start: Vector, end: Vector): LinearSegment | undefined {
  const length = computeNorm(subtractVectors(end, start));
  if (length < GEOMETRY_EPSILON) {
    return undefined;
  }
  return new LinearSegment(start, scaleVector(subtractVectors(end, start), 1 / length), length);
}

function computeMidpoint(left: Vector, right: Vector): Vector {
  return left.map((value, index) => 0.5 * (value + at(right, index)));
}

/** Straight segments joined by circular blends within `maxDeviation`, as in TOTG. */
export class CircularBlendPath implements GeometricPath {
  readonly dof: number;
  readonly length: number;
  private readonly segments: PathSegment[];
  private readonly segmentStarts: Vector;

  constructor(waypoints: Matrix, maxDeviation: number) {
    if (maxDeviation <= 0) {
      throw new Error('maxDeviation must be positive');
    }
    this.dof = at(waypoints, 0).length;
    this.segments = buildBlendedSegments(waypoints, maxDeviation);
    this.segmentStarts = computeCumulativeSum(this.segments.map((segment) => segment.length));
    this.length = at(this.segmentStarts, this.segmentStarts.length - 1);
  }

  get breakpoints(): Vector {
    return [...this.segmentStarts];
  }

  evaluate(s: number, order: DerivativeOrder): Vector {
    const clipped = Math.max(s, 0);
    const index = Math.min(
      Math.max(findIntervalIndex(this.segmentStarts, clipped), 0),
      this.segments.length - 1,
    );
    return at(this.segments, index).evaluate(clipped - at(this.segmentStarts, index), order);
  }
}

function buildBlendedSegments(points: Matrix, maxDeviation: number): PathSegment[] {
  const segments: PathSegment[] = [];
  let currentStart = at(points, 0);
  for (let index = 1; index < points.length - 1; index++) {
    const corner = at(points, index);
    const arc = buildCornerArc(
      computeMidpoint(at(points, index - 1), corner),
      corner,
      computeMidpoint(corner, at(points, index + 1)),
      maxDeviation,
    );
    if (arc === undefined) {
      continue;
    }
    const line = buildLinearSegment(currentStart, arc.evaluate(0, 0));
    if (line !== undefined) {
      segments.push(line);
    }
    segments.push(arc);
    currentStart = arc.evaluate(arc.length, 0);
  }
  const finalLine = buildLinearSegment(currentStart, at(points, points.length - 1));
  if (finalLine !== undefined) {
    segments.push(finalLine);
  }
  if (segments.length === 0) {
    throw new Error('the path has zero length');
  }
  return segments;
}
