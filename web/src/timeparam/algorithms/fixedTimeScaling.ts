/**
 * Classical fixed-shape time scalings s(t) = L sigma(t / T), ported from
 * fixed_time_scaling.py. Only the duration T is chosen, so the hardest point
 * of the path sets the speed everywhere.
 */

import type { GeometricPath } from '../path';
import { SplinePath } from '../path';
import {
  readClock,
  type KinematicLimits,
  type ParameterizationResult,
  type Problem,
  type TimeParameterizer,
} from '../problem';
import type { JointState, PhaseProfile, Trajectory } from '../trajectory';
import { at, clamp, computeLinspace, type Vector } from '../vector';
import { discretizeProblem } from './pathBased';

/** Bisection steps that invert sigma; 2^-60 is below double precision. */
const INVERSION_STEP_COUNT = 60;
const BLEND_CANDIDATES = computeLinspace(0.02, 0.5, 25);
const BLEND_REFINEMENT_COUNT = 17;

type ShapeOrder = 0 | 1 | 2 | 3;

/** A monotonic sigma(tau) on [0, 1] with sigma(0) = 0 and sigma(1) = 1. */
export interface TimeScalingShape {
  /** False when sigma'' jumps, which makes the jerk unbounded. */
  readonly hasBoundedJerk: boolean;
  evaluate(tau: number, order: ShapeOrder): number;
}

/** The minimum-jerk rest-to-rest shape 10 tau^3 - 15 tau^4 + 6 tau^5. */
export class QuinticShape implements TimeScalingShape {
  readonly hasBoundedJerk = true;

  evaluate(tau: number, order: ShapeOrder): number {
    if (order === 0) {
      return tau ** 3 * (10 + tau * (-15 + 6 * tau));
    }
    if (order === 1) {
      return 30 * tau ** 2 * (1 + tau * (-2 + tau));
    }
    if (order === 2) {
      return 60 * tau * (1 + tau * (-3 + 2 * tau));
    }
    return 60 + tau * (-360 + 360 * tau);
  }
}

/** Constant acceleration for `blendFraction` of the time, cruise, then mirror. */
export class TrapezoidalShape implements TimeScalingShape {
  readonly hasBoundedJerk = false;
  private readonly peakSpeed: number;
  private readonly acceleration: number;

  /** `blendFraction` lies in (0, 0.5]; 0.5 gives a triangular profile. */
  constructor(private readonly blendFraction: number) {
    this.peakSpeed = 1 / (1 - blendFraction);
    this.acceleration = this.peakSpeed / blendFraction;
  }

  evaluate(tau: number, order: ShapeOrder): number {
    const blend = this.blendFraction;
    const remaining = 1 - tau;
    const accelerating = tau < blend;
    const braking = tau > 1 - blend;
    if (order === 0) {
      if (accelerating) {
        return 0.5 * this.acceleration * tau ** 2;
      }
      if (braking) {
        return 1 - 0.5 * this.acceleration * remaining ** 2;
      }
      return 0.5 * this.acceleration * blend ** 2 + this.peakSpeed * (tau - blend);
    }
    if (order === 1) {
      if (accelerating) {
        return this.acceleration * tau;
      }
      return braking ? this.acceleration * remaining : this.peakSpeed;
    }
    if (order === 2) {
      if (accelerating) {
        return this.acceleration;
      }
      return braking ? -this.acceleration : 0;
    }
    return 0;
  }
}

/** The trajectory q(L sigma(t / T)) along a path. */
export class FixedShapeTrajectory implements Trajectory {
  constructor(
    private readonly path: GeometricPath,
    private readonly shape: TimeScalingShape,
    readonly duration: number,
  ) {}

  sample(time: number): JointState {
    const tau = clamp(time, 0, this.duration) / this.duration;
    const length = this.path.length;
    const pathPosition = clamp(length * this.shape.evaluate(tau, 0), 0, length);
    const pathSpeed = (length * this.shape.evaluate(tau, 1)) / this.duration;
    const pathAcceleration = (length * this.shape.evaluate(tau, 2)) / this.duration ** 2;
    const first = this.path.evaluate(pathPosition, 1);
    const second = this.path.evaluate(pathPosition, 2);
    return {
      position: this.path.evaluate(pathPosition, 0),
      velocity: first.map((value) => value * pathSpeed),
      acceleration: first.map(
        (value, joint) => value * pathAcceleration + at(second, joint) * pathSpeed ** 2,
      ),
    };
  }
}

/** Returns tau with sigma(tau) = fraction, for fraction in [0, 1]. */
export function invertShape(shape: TimeScalingShape, fraction: number): number {
  let lower = 0;
  let upper = 1;
  for (let step = 0; step < INVERSION_STEP_COUNT; step++) {
    const middle = 0.5 * (lower + upper);
    if (shape.evaluate(middle, 0) < fraction) {
      lower = middle;
    } else {
      upper = middle;
    }
  }
  return 0.5 * (lower + upper);
}

/** Returns the uniform tau grid merged with the tau of every path knot. */
function buildSampleTimes(path: GeometricPath, shape: TimeScalingShape, count: number): Vector {
  // On a cubic spline, |q''| peaks at the knots, which a uniform tau grid
  // steps over at high path speed.
  const knots = path.breakpoints.map((s) => invertShape(shape, s / path.length));
  return [...new Set([...computeLinspace(0, 1, count + 1), ...knots])].sort(
    (left, right) => left - right,
  );
}

/**
 * Returns the smallest T that keeps every sampled joint within the limits.
 *
 * With T = 1, joint velocity, acceleration, and jerk are the coefficients of
 * 1 / T, 1 / T^2, and 1 / T^3. Jerk is checked only for shapes with bounded jerk.
 */
export function computeMinimumDuration(
  path: GeometricPath,
  limits: KinematicLimits,
  shape: TimeScalingShape,
  sampleCount: number,
): number {
  const length = path.length;
  const jerkLimits = shape.hasBoundedJerk ? limits.jerk : undefined;
  let velocityBound = 0;
  let accelerationBound = 0;
  let jerkBound = 0;
  for (const tau of buildSampleTimes(path, shape, sampleCount)) {
    const speed = length * shape.evaluate(tau, 1);
    const acceleration = length * shape.evaluate(tau, 2);
    const pathPosition = clamp(length * shape.evaluate(tau, 0), 0, length);
    const first = path.evaluate(pathPosition, 1);
    const second = path.evaluate(pathPosition, 2);
    const third = jerkLimits === undefined ? undefined : path.evaluate(pathPosition, 3);
    const jerk = length * shape.evaluate(tau, 3);
    first.forEach((tangent, joint) => {
      const curvature = at(second, joint);
      velocityBound = Math.max(
        velocityBound,
        Math.abs(tangent * speed) / at(limits.velocity, joint),
      );
      accelerationBound = Math.max(
        accelerationBound,
        Math.abs(curvature * speed ** 2 + tangent * acceleration) / at(limits.acceleration, joint),
      );
      if (third !== undefined && jerkLimits !== undefined) {
        const jointJerk =
          at(third, joint) * speed ** 3 + 3 * curvature * speed * acceleration + tangent * jerk;
        jerkBound = Math.max(jerkBound, Math.abs(jointJerk) / at(jerkLimits, joint));
      }
    });
  }
  return Math.max(velocityBound, Math.sqrt(accelerationBound), Math.cbrt(jerkBound));
}

/** Returns the blend fraction with the shortest trapezoid, by a coarse then a fine scan. */
export function findFastestBlend(
  path: GeometricPath,
  limits: KinematicLimits,
  sampleCount: number,
): number {
  const findBest = (candidates: Vector): number => {
    const durations = candidates.map((blend) =>
      computeMinimumDuration(path, limits, new TrapezoidalShape(blend), sampleCount),
    );
    return at(candidates, durations.indexOf(Math.min(...durations)));
  };
  const coarse = findBest(BLEND_CANDIDATES);
  const spacing = at(BLEND_CANDIDATES, 1) - at(BLEND_CANDIDATES, 0);
  return findBest(
    computeLinspace(
      Math.max(coarse - spacing, 0.01),
      Math.min(coarse + spacing, 0.5),
      BLEND_REFINEMENT_COUNT,
    ),
  );
}

function buildFixedShapeResult(
  algorithm: string,
  problem: Problem,
  chooseShape: (path: GeometricPath) => TimeScalingShape,
  intervalCount: number,
  startTime: number,
): ParameterizationResult {
  const path = new SplinePath(problem.waypoints);
  const shape = chooseShape(path);
  const duration = computeMinimumDuration(path, problem.limits, shape, intervalCount);
  const discretized = discretizeProblem(path, problem.limits, intervalCount);
  const profile: PhaseProfile = {
    grid: discretized.grid,
    squaredSpeeds: discretized.grid.map((s) => {
      const tau = invertShape(shape, s / path.length);
      return ((path.length * shape.evaluate(tau, 1)) / duration) ** 2;
    }),
    maximumVelocityCurve: discretized.maximumVelocityCurve,
  };
  return {
    algorithm,
    trajectory: new FixedShapeTrajectory(path, shape, duration),
    computationTime: readClock() - startTime,
    path,
    phaseProfile: profile,
  };
}

/** Minimum-jerk (quintic) time scaling. It starts at rest whatever the initial state. */
export class QuinticTimeScaling implements TimeParameterizer {
  readonly name = 'Quintic scaling';

  constructor(private readonly intervalCount = 400) {}

  parameterize(problem: Problem): ParameterizationResult {
    return buildFixedShapeResult(
      this.name,
      problem,
      () => new QuinticShape(),
      this.intervalCount,
      readClock(),
    );
  }
}

/** Trapezoidal velocity time scaling with the fastest blend. It starts at rest. */
export class TrapezoidalTimeScaling implements TimeParameterizer {
  readonly name = 'Trapezoidal scaling';

  constructor(private readonly intervalCount = 400) {}

  parameterize(problem: Problem): ParameterizationResult {
    return buildFixedShapeResult(
      this.name,
      problem,
      (path) => new TrapezoidalShape(findFastestBlend(path, problem.limits, this.intervalCount)),
      this.intervalCount,
      readClock(),
    );
  }
}
