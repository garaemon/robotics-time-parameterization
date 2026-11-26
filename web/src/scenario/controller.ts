/** Builds problems for every algorithm and keeps their timelines. */

import type { RobotModel } from '../robots/models';
import type { Problem } from '../timeparam/problem';
import { at, computeNorm, subtractVectors, type Matrix } from '../timeparam/vector';
import type { Plan, PlanRequest } from './plan';
import { appendSegment, sampleTimeline, type Timeline } from './timeline';

/** Runs plan requests, in a worker or inline. */
export type Planner = (requests: PlanRequest[]) => Promise<Plan[]>;

/** Below this joint-space distance the robot already stands on the first target. */
const SAME_POINT_DISTANCE = 1e-6;
/**
 * A moving robot keeps following its old trajectory for this many seconds
 * before it turns toward the new target. A spline that turned right at the
 * start would need curvature that caps the speed below the current one.
 */
const LEAD_IN_TIME = 0.25;

/** Returns the waypoints from `start` through the target loop. */
export function buildWaypoints(start: readonly number[], targetJoints: Matrix): Matrix {
  return dropRepeatedPoints([[...start], ...targetJoints]);
}

/** Returns the waypoints without points that repeat their predecessor. */
function dropRepeatedPoints(points: Matrix): Matrix {
  return points.filter(
    (point, index) =>
      index === 0 ||
      computeNorm(subtractVectors(point, at(points, index - 1))) >= SAME_POINT_DISTANCE,
  );
}

export class ScenarioController {
  private timelines: Timeline[] = [];

  constructor(
    private readonly model: RobotModel,
    private readonly algorithmCount: number,
    private readonly planner: Planner,
  ) {}

  getTimelines(): readonly Timeline[] {
    return this.timelines;
  }

  /** Plans every algorithm from rest at the home pose, replacing all timelines. */
  async planFromRest(targetJoints: Matrix): Promise<void> {
    const problem: Problem = {
      waypoints: buildWaypoints(this.model.homePose, targetJoints),
      limits: this.model.limits,
    };
    const plans = await this.planner(
      Array.from({ length: this.algorithmCount }, (_, algorithmIndex) => ({
        algorithmIndex,
        problem,
      })),
    );
    this.timelines = plans.map((plan) => [{ startTime: 0, plan, startedMoving: false }]);
  }

  /** Replans every algorithm from its own state at `time` toward the new target. */
  async replanAt(time: number, targetJoints: Matrix): Promise<void> {
    const requests = this.timelines.map((timeline, algorithmIndex) => {
      const state = sampleTimeline(timeline, time);
      const leadIn = [1, 2, 3].map(
        (step) => sampleTimeline(timeline, time + (LEAD_IN_TIME * step) / 3).position,
      );
      const moving = state.velocity.some((value) => value !== 0);
      const problem: Problem = {
        waypoints: moving
          ? dropRepeatedPoints([state.position, ...leadIn, ...targetJoints])
          : buildWaypoints(state.position, targetJoints),
        limits: this.model.limits,
        initialVelocity: state.velocity,
        initialAcceleration: state.acceleration,
      };
      return { algorithmIndex, problem };
    });
    const plans = await this.planner(requests);
    this.timelines = this.timelines.map((timeline, algorithmIndex) => {
      const request = at(requests, algorithmIndex);
      const startedMoving = (request.problem.initialVelocity ?? []).some((value) => value !== 0);
      return appendSegment(timeline, {
        startTime: time,
        plan: at(plans, algorithmIndex),
        startedMoving,
      });
    });
  }
}
