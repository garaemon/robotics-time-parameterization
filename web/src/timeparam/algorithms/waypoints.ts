/** Helpers for algorithms that time a list of waypoints, ported from waypoints.py. */

import { resolvePath, type ParameterizationResult, type Problem } from '../problem';
import { QuinticWaypointTrajectory } from '../trajectory';
import { computeLinspace, type Matrix, type Vector } from '../vector';

export interface TimedWaypoints {
  readonly times: Vector;
  readonly positions: Matrix;
  readonly velocities: Matrix;
  readonly accelerations: Matrix;
}

/** Returns `sampleCount` points evenly spaced in s along the problem path. */
export function sampleProblemWaypoints(problem: Problem, sampleCount: number): Matrix {
  const path = resolvePath(problem);
  return computeLinspace(0, path.length, sampleCount).map((s) => path.evaluate(s, 0));
}

export function buildWaypointResult(
  algorithm: string,
  timed: TimedWaypoints,
  computationTime: number,
): ParameterizationResult {
  return {
    algorithm,
    trajectory: new QuinticWaypointTrajectory(
      timed.times,
      timed.positions,
      timed.velocities,
      timed.accelerations,
    ),
    computationTime,
  };
}

/** Returns the shortest duration of each segment that the velocity limits allow. */
export function computeVelocityLimitedDurations(positions: Matrix, velocityLimits: Vector): Vector {
  return positions
    .slice(1)
    .map((point, index) =>
      Math.max(
        ...point.map(
          (value, joint) =>
            Math.abs(value - (positions[index]?.[joint] ?? 0)) / (velocityLimits[joint] ?? 1),
        ),
      ),
    );
}
