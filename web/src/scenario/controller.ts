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
export interface ReplanOptions {
  /**
   * Seconds a moving robot keeps following its old trajectory before it turns
   * toward the new target. A spline that turned right at the start would need
   * curvature that caps the speed below the current one.
   */
  readonly leadInTime: number;
}

const DEFAULT_REPLAN_OPTIONS: ReplanOptions = { leadInTime: 0.25 };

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
    /** Algorithms that start from any state themselves and skip the lead-in. */
    private readonly directStartAlgorithms: readonly number[] = [],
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

  /** Replaces all timelines with the robot standing still at `joints`. */
  holdAt(joints: readonly number[]): void {
    const position = [...joints];
    const still = position.map(() => 0);
    const plan: Plan = {
      algorithmIndex: 0,
      duration: 0,
      computationTime: 0,
      positions: [position],
      velocities: [still],
      accelerations: [still],
    };
    this.timelines = Array.from({ length: this.algorithmCount }, (_, algorithmIndex) => [
      { startTime: 0, plan: { ...plan, algorithmIndex }, startedMoving: false },
    ]);
  }

  /**
   * Replans every algorithm from its own state at `time` toward the new target.
   *
   * An algorithm already resting on the target keeps its timeline, since a
   * one-point path has nothing to time.
   */
  async replanAt(
    time: number,
    targetJoints: Matrix,
    options: ReplanOptions = DEFAULT_REPLAN_OPTIONS,
  ): Promise<void> {
    const requests = this.timelines.flatMap((timeline, algorithmIndex) => {
      const leadInTime = this.directStartAlgorithms.includes(algorithmIndex)
        ? 0
        : options.leadInTime;
      const problem = this.buildReplanProblem(timeline, time, targetJoints, leadInTime);
      return problem === undefined ? [] : [{ algorithmIndex, problem }];
    });
    if (requests.length === 0) {
      return;
    }
    const plans = await this.planner(requests);
    this.timelines = this.timelines.map((timeline, algorithmIndex) => {
      const index = requests.findIndex((request) => request.algorithmIndex === algorithmIndex);
      if (index < 0) {
        return timeline;
      }
      const request = at(requests, index);
      const startedMoving = (request.problem.initialVelocity ?? []).some((value) => value !== 0);
      return appendSegment(timeline, { startTime: time, plan: at(plans, index), startedMoving });
    });
  }

  private buildReplanProblem(
    timeline: Timeline,
    time: number,
    targetJoints: Matrix,
    leadInTime: number,
  ): Problem | undefined {
    const state = sampleTimeline(timeline, time);
    const moving = state.velocity.some((value) => value !== 0);
    const leadIn =
      leadInTime > 0
        ? [1, 2, 3].map((step) => sampleTimeline(timeline, time + (leadInTime * step) / 3).position)
        : [];
    const waypoints = moving
      ? dropRepeatedPoints([state.position, ...leadIn, ...targetJoints])
      : buildWaypoints(state.position, targetJoints);
    if (waypoints.length < 2) {
      return undefined;
    }
    return {
      waypoints,
      limits: this.model.limits,
      initialVelocity: state.velocity,
      initialAcceleration: state.acceleration,
    };
  }

  /** Drops segments that ended before `time`, keeping the one active at `time`. */
  pruneBefore(time: number): void {
    this.timelines = this.timelines.map((timeline) => {
      const active = timeline.filter((segment) => segment.startTime <= time).length - 1;
      return timeline.slice(Math.max(active, 0));
    });
  }
}
