/** Plans stitched in time: each replan cuts the timeline and appends a new plan. */

import type { JointState } from '../timeparam/trajectory';
import { at } from '../timeparam/vector';
import { samplePlan, type Plan } from './plan';

export interface TimelineSegment {
  /** Scenario time at which the plan starts (s). */
  readonly startTime: number;
  readonly plan: Plan;
  /** True when the plan was asked to continue a nonzero velocity. */
  readonly startedMoving: boolean;
}

export type Timeline = readonly TimelineSegment[];

/** Returns the segment active at `time`: the last one that starts at or before it. */
export function findSegment(timeline: Timeline, time: number): TimelineSegment {
  let active = at(timeline, 0);
  for (const segment of timeline) {
    if (segment.startTime <= time) {
      active = segment;
    }
  }
  return active;
}

export function sampleTimeline(timeline: Timeline, time: number): JointState {
  const segment = findSegment(timeline, time);
  return samplePlan(segment.plan, time - segment.startTime);
}

/** Returns the time at which the last plan comes to rest. */
export function computeFinishTime(timeline: Timeline): number {
  const last = at(timeline, timeline.length - 1);
  return last.startTime + last.plan.duration;
}

/** Returns the timeline cut at `time` with `segment` appended. */
export function appendSegment(timeline: Timeline, segment: TimelineSegment): Timeline {
  return [...timeline.filter((existing) => existing.startTime < segment.startTime), segment];
}

/**
 * Returns the largest joint velocity jump at the start of each later segment (rad/s).
 *
 * A jump means the new plan ignored the velocity the robot had, which a real
 * robot cannot follow.
 */
export function computeVelocityJumps(timeline: Timeline): number[] {
  return timeline.slice(1).map((segment, index) => {
    const previous = at(timeline, index);
    const before = samplePlan(previous.plan, segment.startTime - previous.startTime).velocity;
    const after = samplePlan(segment.plan, 0).velocity;
    return Math.max(...before.map((value, joint) => Math.abs(value - at(after, joint))));
  });
}
