/** Time-indexed trajectories, ported from trajectory.py. */

import type { GeometricPath } from './path';
import {
  at,
  clamp,
  computeCumulativeSum,
  findIntervalIndex,
  type Matrix,
  type Vector,
} from './vector';

export interface JointState {
  readonly position: Vector;
  readonly velocity: Vector;
  readonly acceleration: Vector;
}

/** A joint trajectory defined for t in [0, duration] seconds. */
export interface Trajectory {
  readonly duration: number;
  /** Returns the joint state at `time`, clipped to [0, duration]. */
  sample(time: number): JointState;
}

/** x = sdot^2 sampled on a grid of path positions, with the MVC when known. */
export interface PhaseProfile {
  readonly grid: Vector;
  readonly squaredSpeeds: Vector;
  readonly maximumVelocityCurve?: Vector;
}

/** Returns the time at each grid point when sddot is constant per interval. */
export function computeKnotTimes(profile: PhaseProfile): Vector {
  const speeds = profile.squaredSpeeds.map((value) => Math.sqrt(Math.max(value, 0)));
  const durations = speeds.slice(1).map((speed, index) => {
    const speedSum = at(speeds, index) + speed;
    if (speedSum <= 0) {
      throw new Error('the profile stops inside the path');
    }
    return (2 * (at(profile.grid, index + 1) - at(profile.grid, index))) / speedSum;
  });
  return computeCumulativeSum(durations);
}

/** The trajectory q(s(t)) for a path and a speed profile along it. */
export class PhaseProfileTrajectory implements Trajectory {
  readonly duration: number;
  private readonly knotTimes: Vector;
  private readonly speeds: Vector;
  private readonly pathAccelerations: Vector;

  constructor(
    private readonly path: GeometricPath,
    private readonly profile: PhaseProfile,
  ) {
    this.knotTimes = computeKnotTimes(profile);
    this.duration = at(this.knotTimes, this.knotTimes.length - 1);
    this.speeds = profile.squaredSpeeds.map((value) => Math.sqrt(Math.max(value, 0)));
    this.pathAccelerations = profile.squaredSpeeds
      .slice(1)
      .map(
        (value, index) =>
          (value - at(profile.squaredSpeeds, index)) /
          (2 * (at(profile.grid, index + 1) - at(profile.grid, index))),
      );
  }

  sample(time: number): JointState {
    const clipped = Math.min(Math.max(time, 0), this.duration);
    const index = clamp(
      findIntervalIndex(this.knotTimes, clipped),
      0,
      this.pathAccelerations.length - 1,
    );
    const elapsed = clipped - at(this.knotTimes, index);
    const startSpeed = at(this.speeds, index);
    const pathAcceleration = at(this.pathAccelerations, index);
    const pathPosition = Math.min(
      at(this.profile.grid, index) + startSpeed * elapsed + 0.5 * pathAcceleration * elapsed ** 2,
      at(this.profile.grid, index + 1),
    );
    const pathSpeed = Math.max(startSpeed + pathAcceleration * elapsed, 0);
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

/** Quintic Hermite interpolation of timed waypoints, as ROS controllers do. */
export class QuinticWaypointTrajectory implements Trajectory {
  readonly duration: number;

  constructor(
    readonly times: Vector,
    private readonly positions: Matrix,
    private readonly velocities: Matrix,
    private readonly accelerations: Matrix,
  ) {
    this.duration = at(times, times.length - 1);
  }

  sample(time: number): JointState {
    const clipped = Math.min(Math.max(time, 0), this.duration);
    const index = clamp(findIntervalIndex(this.times, clipped), 0, this.times.length - 2);
    const width = at(this.times, index + 1) - at(this.times, index);
    const elapsed = clipped - at(this.times, index);
    const startPosition = at(this.positions, index);
    const position: number[] = [];
    const velocity: number[] = [];
    const acceleration: number[] = [];
    startPosition.forEach((_, joint) => {
      const c = computeQuinticCoefficients(
        width,
        at(startPosition, joint),
        at(at(this.velocities, index), joint),
        at(at(this.accelerations, index), joint),
        at(at(this.positions, index + 1), joint),
        at(at(this.velocities, index + 1), joint),
        at(at(this.accelerations, index + 1), joint),
      );
      const powers = [1, elapsed, elapsed ** 2, elapsed ** 3, elapsed ** 4, elapsed ** 5];
      position.push(c.reduce((sum, coefficient, k) => sum + coefficient * at(powers, k), 0));
      velocity.push(
        c.reduce(
          (sum, coefficient, k) => (k >= 1 ? sum + k * coefficient * at(powers, k - 1) : sum),
          0,
        ),
      );
      acceleration.push(
        c.reduce(
          (sum, coefficient, k) =>
            k >= 2 ? sum + k * (k - 1) * coefficient * at(powers, k - 2) : sum,
          0,
        ),
      );
    });
    return { position, velocity, acceleration };
  }
}

/** Returns c0..c5 of the quintic matching both boundary states over `width`. */
export function computeQuinticCoefficients(
  width: number,
  startPosition: number,
  startVelocity: number,
  startAcceleration: number,
  endPosition: number,
  endVelocity: number,
  endAcceleration: number,
): number[] {
  const gap = endPosition - startPosition;
  const c3 =
    (20 * gap -
      (8 * endVelocity + 12 * startVelocity) * width -
      (3 * startAcceleration - endAcceleration) * width ** 2) /
    (2 * width ** 3);
  const c4 =
    (-30 * gap +
      (14 * endVelocity + 16 * startVelocity) * width +
      (3 * startAcceleration - 2 * endAcceleration) * width ** 2) /
    (2 * width ** 4);
  const c5 =
    (12 * gap -
      6 * (endVelocity + startVelocity) * width +
      (endAcceleration - startAcceleration) * width ** 2) /
    (2 * width ** 5);
  return [startPosition, startVelocity, 0.5 * startAcceleration, c3, c4, c5];
}
