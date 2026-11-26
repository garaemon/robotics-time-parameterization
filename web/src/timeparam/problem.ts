/** Inputs and outputs shared by every algorithm, ported from problem.py. */

import { SplinePath, type GeometricPath } from './path';
import type { PhaseProfile, Trajectory } from './trajectory';
import { computeNorm, createFilled, scaleVector, type Matrix, type Vector } from './vector';

/** Symmetric per-joint bounds. `jerk` is read only by jerk-aware algorithms. */
export interface KinematicLimits {
  readonly velocity: Vector;
  readonly acceleration: Vector;
  readonly jerk?: Vector;
}

/**
 * A time parameterization problem. The robot ends at rest at the last waypoint.
 *
 * It starts with `initialVelocity` and `initialAcceleration`, or at rest when unset.
 */
export interface Problem {
  readonly waypoints: Matrix;
  readonly limits: KinematicLimits;
  readonly initialVelocity?: Vector;
  readonly initialAcceleration?: Vector;
}

export interface ParameterizationResult {
  readonly algorithm: string;
  readonly trajectory: Trajectory;
  /** Wall-clock time of the algorithm in milliseconds. */
  readonly computationTime: number;
  readonly path?: GeometricPath;
  readonly phaseProfile?: PhaseProfile;
}

export interface TimeParameterizer {
  readonly name: string;
  /** Returns the trajectory, or throws when none is found. */
  parameterize(problem: Problem): ParameterizationResult;
}

export function getDof(problem: Problem): number {
  return problem.limits.velocity.length;
}

export function getStartVelocity(problem: Problem): Vector {
  return problem.initialVelocity ?? createFilled(getDof(problem), 0);
}

export function getStartAcceleration(problem: Problem): Vector {
  return problem.initialAcceleration ?? createFilled(getDof(problem), 0);
}

export function startsMoving(problem: Problem): boolean {
  return getStartVelocity(problem).some((value) => value !== 0);
}

/** Returns the spline through the waypoints, leaving along the initial velocity if any. */
export function resolvePath(problem: Problem): GeometricPath {
  if (!startsMoving(problem)) {
    return new SplinePath(problem.waypoints);
  }
  const velocity = getStartVelocity(problem);
  return new SplinePath(problem.waypoints, scaleVector(velocity, 1 / computeNorm(velocity)));
}

/** Returns milliseconds from a monotonic clock. */
export function readClock(): number {
  return performance.now();
}
