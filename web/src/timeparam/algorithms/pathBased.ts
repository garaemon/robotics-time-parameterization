/** Helpers for algorithms that parameterize a fixed path, ported from path_based.py. */

import type { GeometricPath } from '../path';
import {
  buildKinematicConstraints,
  buildPathGrid,
  computeMaximumVelocityCurve,
  type PathConstraints,
} from '../phasePlane';
import type { KinematicLimits, ParameterizationResult } from '../problem';
import { PhaseProfileTrajectory } from '../trajectory';
import { at, computeDot, type Vector } from '../vector';

export interface DiscretizedProblem {
  readonly path: GeometricPath;
  readonly constraints: PathConstraints;
  readonly maximumVelocityCurve: Vector;
  readonly grid: Vector;
  readonly steps: Vector;
}

export function discretizeProblem(
  path: GeometricPath,
  limits: KinematicLimits,
  intervalCount: number,
): DiscretizedProblem {
  const grid = buildPathGrid(path, intervalCount);
  const constraints = buildKinematicConstraints(path, limits, grid);
  return {
    path,
    constraints,
    maximumVelocityCurve: computeMaximumVelocityCurve(constraints),
    grid,
    steps: grid.slice(1).map((value, index) => value - at(grid, index)),
  };
}

/** Returns sdot^2 at s = 0 from projecting the joint velocity onto q'(0). */
export function computeInitialSquaredSpeed(path: GeometricPath, initialVelocity: Vector): number {
  const tangent = path.evaluate(0, 1);
  const pathSpeed = computeDot(tangent, initialVelocity) / computeDot(tangent, tangent);
  return Math.max(pathSpeed, 0) ** 2;
}

export function buildProfileResult(
  algorithm: string,
  discretized: DiscretizedProblem,
  squaredSpeeds: Vector,
  computationTime: number,
): ParameterizationResult {
  const profile = {
    grid: discretized.grid,
    squaredSpeeds: squaredSpeeds.map((value) => Math.max(value, 0)),
    maximumVelocityCurve: discretized.maximumVelocityCurve,
  };
  return {
    algorithm,
    trajectory: new PhaseProfileTrajectory(discretized.path, profile),
    computationTime,
    path: discretized.path,
    phaseProfile: profile,
  };
}
