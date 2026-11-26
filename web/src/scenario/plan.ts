/**
 * Plans serialized as dense samples, so they can cross the worker boundary.
 *
 * A Trajectory is a class instance and cannot be posted between threads, so
 * the worker samples it at a fixed rate and the UI interpolates the samples.
 */

import { buildAlgorithms, type AlgorithmSettings } from '../timeparam';
import type { Problem } from '../timeparam/problem';
import type { JointState } from '../timeparam/trajectory';
import { at, type Matrix, type Vector } from '../timeparam/vector';

/** Samples per second of every serialized plan. */
export const SAMPLE_RATE = 200;

export interface PlanRequest {
  readonly algorithmIndex: number;
  readonly problem: Problem;
}

export interface SerializedPhaseProfile {
  readonly grid: Vector;
  readonly squaredSpeeds: Vector;
  readonly maximumVelocityCurve: Vector;
}

export interface Plan {
  readonly algorithmIndex: number;
  /** Undefined when the algorithm found a trajectory. */
  readonly error?: string;
  readonly duration: number;
  /** Wall-clock time of the algorithm (ms). */
  readonly computationTime: number;
  /** Rows are samples at k / SAMPLE_RATE seconds, plus one at `duration`. */
  readonly positions: Matrix;
  readonly velocities: Matrix;
  readonly accelerations: Matrix;
  readonly phaseProfile?: SerializedPhaseProfile;
}

/** Returns the plan of one algorithm, or a plan that holds still when it fails. */
export function computePlan(settings: AlgorithmSettings, request: PlanRequest): Plan {
  const algorithm = at(buildAlgorithms(settings), request.algorithmIndex);
  try {
    const result = algorithm.parameterize(request.problem);
    const { duration } = result.trajectory;
    const sampleCount = Math.floor(duration * SAMPLE_RATE);
    const times = [...Array.from({ length: sampleCount + 1 }, (_, k) => k / SAMPLE_RATE), duration];
    const states = times.map((time) => result.trajectory.sample(time));
    const profile = result.phaseProfile;
    return {
      algorithmIndex: request.algorithmIndex,
      duration,
      computationTime: result.computationTime,
      positions: states.map((state) => state.position),
      velocities: states.map((state) => state.velocity),
      accelerations: states.map((state) => state.acceleration),
      phaseProfile:
        profile === undefined
          ? undefined
          : {
              grid: profile.grid,
              squaredSpeeds: profile.squaredSpeeds,
              maximumVelocityCurve: profile.maximumVelocityCurve ?? [],
            },
    };
  } catch (error) {
    const start = at(request.problem.waypoints, 0);
    const still = start.map(() => 0);
    return {
      algorithmIndex: request.algorithmIndex,
      error: error instanceof Error ? error.message : String(error),
      duration: 0,
      computationTime: 0,
      positions: [start],
      velocities: [still],
      accelerations: [still],
    };
  }
}

/** Returns the state `elapsed` seconds into the plan; it rests at the end afterward. */
export function samplePlan(plan: Plan, elapsed: number): JointState {
  const last = plan.positions.length - 1;
  if (elapsed >= plan.duration || last === 0) {
    const position = at(plan.positions, last);
    return { position, velocity: position.map(() => 0), acceleration: position.map(() => 0) };
  }
  const clipped = Math.max(elapsed, 0);
  const index = Math.min(Math.floor(clipped * SAMPLE_RATE), last - 1);
  const startTime = index / SAMPLE_RATE;
  const endTime = index + 1 === last ? plan.duration : (index + 1) / SAMPLE_RATE;
  const weight = endTime > startTime ? (clipped - startTime) / (endTime - startTime) : 0;
  const blend = (rows: Matrix): Vector =>
    at(rows, index).map(
      (value, joint) => value + weight * (at(at(rows, index + 1), joint) - value),
    );
  return {
    position: blend(plan.positions),
    velocity: blend(plan.velocities),
    acceleration: blend(plan.accelerations),
  };
}
