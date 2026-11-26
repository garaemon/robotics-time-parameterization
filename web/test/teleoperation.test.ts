import { beforeAll, describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { computeForwardKinematics, solveInverseKinematics } from '../src/robots/kinematics';
import { ROBOT_MODELS } from '../src/robots/models';
import { ScenarioController } from '../src/scenario/controller';
import { computePlan } from '../src/scenario/plan';
import { computeVelocityJumps, sampleTimeline } from '../src/scenario/timeline';
import { TELEOPERATION_SETTINGS } from '../src/scenario/teleoperation';
import { buildAlgorithms } from '../src/timeparam';

const NAMES = buildAlgorithms(TELEOPERATION_SETTINGS).map((algorithm) => algorithm.name);
const MODEL = ROBOT_MODELS[0]!;
const CONTROL_PERIOD = 0.05;
const CYCLES = 30;
const JERK_LIMITED = NAMES.indexOf('Jerk-limited (Ruckig-style)');
const recordedWaypointCounts: number[][] = NAMES.map(() => []);

/** Streams a hand target that sweeps sideways, like an operator moving a joystick. */
async function runTeleoperation(): Promise<ScenarioController> {
  const controller = new ScenarioController(
    MODEL,
    NAMES.length,
    async (requests) => {
      requests.forEach((request) =>
        recordedWaypointCounts[request.algorithmIndex]?.push(request.problem.waypoints.length),
      );
      return requests.map((request) => computePlan(TELEOPERATION_SETTINGS, request));
    },
    [JERK_LIMITED],
  );
  controller.holdAt(MODEL.readyPose);
  const ready = computeForwardKinematics(MODEL, MODEL.readyPose)[0]!;
  let seed: readonly number[] = MODEL.readyPose;
  for (let cycle = 1; cycle <= CYCLES; cycle++) {
    const time = cycle * CONTROL_PERIOD;
    const target = {
      position: ready.position.clone().add(new Vector3(0, 0.12 * Math.sin(2 * time), 0)),
      orientation: ready.orientation,
    };
    seed = solveInverseKinematics(MODEL, [target], seed).joints;
    await controller.replanAt(time, [[...seed]], { leadInTime: 0.1 });
  }
  return controller;
}

describe('teleoperation', () => {
  let controller: ScenarioController;

  beforeAll(async () => {
    controller = await runTeleoperation();
  });

  it('should plan every cycle without errors', () => {
    const errors = controller
      .getTimelines()
      .flatMap((timeline, index) =>
        timeline.some((segment) => segment.plan.error) ? [NAMES[index]] : [],
      );

    expect(errors).toEqual([]);
  });

  it('should keep the jerk-limited planner continuous', () => {
    const timeline = controller.getTimelines()[NAMES.indexOf('Jerk-limited (Ruckig-style)')]!;

    expect(Math.max(...computeVelocityJumps(timeline))).toBeLessThan(0.02);
  });

  it('should send the jerk-limited planner straight to the goal', () => {
    expect(new Set(recordedWaypointCounts[JERK_LIMITED])).toEqual(new Set([2]));
  });

  it('should make TOTG restart from rest every cycle', () => {
    const timeline = controller.getTimelines()[NAMES.indexOf('TOTG')]!;

    expect(sampleTimeline(timeline, CYCLES * CONTROL_PERIOD).velocity.every((v) => v === 0)).toBe(
      true,
    );
  });

  it('should drop segments older than the window', () => {
    controller.pruneBefore(1.0);

    controller.getTimelines().forEach((timeline) => {
      expect(timeline.filter((segment) => segment.startTime < 1.0).length).toBeLessThanOrEqual(1);
    });
  });
});

describe('holding still', () => {
  it('should not replan an algorithm already resting on the goal', async () => {
    const controller = new ScenarioController(MODEL, NAMES.length, async (requests) =>
      requests.map((request) => computePlan(TELEOPERATION_SETTINGS, request)),
    );
    controller.holdAt(MODEL.readyPose);

    await controller.replanAt(0.5, [[...MODEL.readyPose]], { leadInTime: 0.1 });

    controller.getTimelines().forEach((timeline) => {
      expect(timeline).toHaveLength(1);
    });
  });
});
