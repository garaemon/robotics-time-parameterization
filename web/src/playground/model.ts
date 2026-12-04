/** Waypoint editing and algorithm runs for the two-joint playground. */

import type { KinematicLimits, TimeParameterizer } from '../timeparam/problem';
import type { JointState, PhaseProfile } from '../timeparam/trajectory';
import {
  addVectors,
  at,
  clamp,
  computeDot,
  computeNorm,
  scaleVector,
  subtractVectors,
  type Matrix,
  type Vector,
} from '../timeparam/vector';

export type PlaygroundLimits = Required<KinematicLimits>;

/** Joint angles (rad) of a gentle S that every algorithm handles. */
export const DEFAULT_PLAYGROUND_WAYPOINTS: Matrix = [
  [-1.6, -0.9],
  [-0.6, 0.9],
  [0.5, -0.7],
  [1.6, 0.8],
];

export const DEFAULT_PLAYGROUND_LIMITS: PlaygroundLimits = {
  velocity: [1.0, 1.0],
  acceleration: [2.0, 2.0],
  jerk: [10.0, 10.0],
};

/** Samples per second of each trajectory, enough for a smooth jerk estimate. */
export const PLAYGROUND_SAMPLE_RATE = 100;
/** Caps the samples of a very slow plan, so one run cannot stall the page. */
const MAX_SAMPLE_COUNT = 6000;

export interface TimedState extends JointState {
  readonly time: number;
}

export interface PlaygroundRun {
  readonly name: string;
  /** Seconds; NaN when the algorithm failed. */
  readonly duration: number;
  /** Milliseconds. */
  readonly computationTime: number;
  readonly samples: readonly TimedState[];
  readonly error?: string;
  /** Path speed along the path, for the algorithms that plan one. */
  readonly phaseProfile?: PhaseProfile;
}

/** Returns the parameter in [0, 1] of the point on segment [start, end] closest to `point`. */
function projectOntoSegment(start: Vector, end: Vector, point: Vector): number {
  const direction = subtractVectors(end, start);
  const lengthSquared = computeDot(direction, direction);
  if (lengthSquared === 0) {
    return 0;
  }
  return computeDot(subtractVectors(point, start), direction) / lengthSquared;
}

function measureSegmentDistance(start: Vector, end: Vector, point: Vector): number {
  const parameter = clamp(projectOntoSegment(start, end, point), 0, 1);
  const closest = addVectors(start, scaleVector(subtractVectors(end, start), parameter));
  return computeNorm(subtractVectors(point, closest));
}

/**
 * Returns the waypoints with `point` added where it bends the path least.
 *
 * A point past either end extends the path there instead of splitting the end segment.
 */
export function insertWaypoint(waypoints: Matrix, point: Vector): Matrix {
  const distances = waypoints
    .slice(1)
    .map((end, index) => measureSegmentDistance(at(waypoints, index), end, point));
  const nearest = distances.indexOf(Math.min(...distances));
  const lastSegment = waypoints.length - 2;
  const parameter = projectOntoSegment(at(waypoints, nearest), at(waypoints, nearest + 1), point);
  if (nearest === 0 && parameter < 0) {
    return [point, ...waypoints];
  }
  if (nearest === lastSegment && parameter > 1) {
    return [...waypoints, point];
  }
  return [...waypoints.slice(0, nearest + 1), point, ...waypoints.slice(nearest + 1)];
}

export function moveWaypoint(waypoints: Matrix, index: number, point: Vector): Matrix {
  return waypoints.map((waypoint, current) => (current === index ? point : waypoint));
}

/** Returns the waypoints without the one at `index`, unless only two remain. */
export function removeWaypoint(waypoints: Matrix, index: number): Matrix {
  return waypoints.length <= 2 ? waypoints : waypoints.filter((_, current) => current !== index);
}

/** Returns the index of the closest waypoint within `radius`, or undefined. */
export function findNearestWaypoint(
  waypoints: Matrix,
  point: Vector,
  radius: number,
): number | undefined {
  const distances = waypoints.map((waypoint) => computeNorm(subtractVectors(waypoint, point)));
  const nearest = distances.indexOf(Math.min(...distances));
  return at(distances, nearest) <= radius ? nearest : undefined;
}

function runAlgorithm(
  algorithm: TimeParameterizer,
  waypoints: Matrix,
  limits: PlaygroundLimits,
): PlaygroundRun {
  try {
    const result = algorithm.parameterize({ waypoints, limits });
    const { trajectory } = result;
    const count = Math.min(
      Math.ceil(trajectory.duration * PLAYGROUND_SAMPLE_RATE),
      MAX_SAMPLE_COUNT,
    );
    const samples = Array.from({ length: count + 1 }, (_, index) => {
      const time = (index / count) * trajectory.duration;
      return { time, ...trajectory.sample(time) };
    });
    return {
      name: algorithm.name,
      duration: trajectory.duration,
      computationTime: result.computationTime,
      samples,
      phaseProfile: result.phaseProfile,
    };
  } catch (error) {
    return {
      name: algorithm.name,
      duration: Number.NaN,
      computationTime: Number.NaN,
      samples: [],
      error: error instanceof Error ? error.message : String(error),
    };
  }
}

/** Runs every algorithm on the same problem; a failure becomes an `error`, never a throw. */
export function runPlayground(
  algorithms: readonly TimeParameterizer[],
  waypoints: Matrix,
  limits: PlaygroundLimits,
): PlaygroundRun[] {
  return algorithms.map((algorithm) => runAlgorithm(algorithm, waypoints, limits));
}

/** Returns the state at `time`, holding the last sample after the run ends. */
export function sampleRun(run: PlaygroundRun, time: number): TimedState | undefined {
  if (run.samples.length === 0) {
    return undefined;
  }
  const index = clamp(
    Math.round((time / run.duration) * (run.samples.length - 1)),
    0,
    run.samples.length - 1,
  );
  return at(run.samples, index);
}

export interface PeakUsage {
  /** Highest |velocity| / limit over all joints and samples; 1 is at the limit. */
  readonly velocity: number;
  readonly acceleration: number;
}

/** Returns how close a run comes to its limits; NaN for a failed run. */
export function computePeakUsage(run: PlaygroundRun, limits: PlaygroundLimits): PeakUsage {
  const findPeak = (pick: (state: TimedState) => Vector, bounds: Vector): number =>
    run.samples.length === 0
      ? Number.NaN
      : Math.max(
          ...run.samples.flatMap((state) =>
            pick(state).map((value, joint) => Math.abs(value) / at(bounds, joint)),
          ),
        );
  return {
    velocity: findPeak((state) => state.velocity, limits.velocity),
    acceleration: findPeak((state) => state.acceleration, limits.acceleration),
  };
}
