/** Numbers that compare the algorithms on one scenario. */

import type { KinematicLimits } from '../timeparam/problem';
import type { JointState } from '../timeparam/trajectory';
import { at } from '../timeparam/vector';
import { SAMPLE_RATE } from './plan';
import { computeFinishTime, computeVelocityJumps, sampleTimeline, type Timeline } from './timeline';

export interface TimelineMetrics {
  readonly finishTime: number;
  /** Sum over every plan of the algorithm (ms). */
  readonly computationTime: number;
  /** Mean over the plans in the window (ms). */
  readonly meanComputationTime: number;
  /** Peak |value| / limit over joints and samples; above 1 violates the limit. */
  readonly velocityUsage: number;
  readonly accelerationUsage: number;
  /** From finite differences, so an acceleration step shows as a spike. */
  readonly jerkUsage: number;
  /** Largest velocity jump at a replan, undefined without replans (rad/s). */
  readonly velocityJump: number | undefined;
  readonly errors: string[];
}

/** Returns the stitched states at `rate` from `startTime` to `endTime`. */
export function sampleUniformly(
  timeline: Timeline,
  endTime: number,
  rate = SAMPLE_RATE,
  startTime = 0,
): JointState[] {
  const count = Math.max(1, Math.ceil((endTime - startTime) * rate));
  return Array.from({ length: count + 1 }, (_, index) =>
    sampleTimeline(timeline, startTime + index / rate),
  );
}

function computePeakRatio(rows: number[][], limits: readonly number[]): number {
  let peak = 0;
  for (const row of rows) {
    row.forEach((value, joint) => {
      peak = Math.max(peak, Math.abs(value) / at(limits, joint));
    });
  }
  return peak;
}

export function computeTimelineMetrics(
  timeline: Timeline,
  limits: KinematicLimits,
  startTime = 0,
): TimelineMetrics {
  const finishTime = computeFinishTime(timeline);
  const states = sampleUniformly(timeline, finishTime, SAMPLE_RATE, startTime);
  const jerks = states
    .slice(1)
    .map((state, index) =>
      state.acceleration.map(
        (value, joint) => (value - at(at(states, index).acceleration, joint)) * SAMPLE_RATE,
      ),
    );
  const jumps = computeVelocityJumps(timeline);
  return {
    finishTime,
    computationTime: timeline.reduce((sum, segment) => sum + segment.plan.computationTime, 0),
    meanComputationTime:
      timeline.reduce((sum, segment) => sum + segment.plan.computationTime, 0) /
      Math.max(1, timeline.filter((segment) => segment.plan.duration > 0).length),
    velocityUsage: computePeakRatio(
      states.map((state) => state.velocity),
      limits.velocity,
    ),
    accelerationUsage: computePeakRatio(
      states.map((state) => state.acceleration),
      limits.acceleration,
    ),
    jerkUsage: computePeakRatio(
      jerks,
      limits.jerk ?? limits.acceleration.map((value) => 10 * value),
    ),
    velocityJump: jumps.length === 0 ? undefined : Math.max(...jumps),
    errors: timeline.flatMap((segment) =>
      segment.plan.error === undefined ? [] : [segment.plan.error],
    ),
  };
}
