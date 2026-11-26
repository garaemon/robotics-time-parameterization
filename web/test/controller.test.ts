import { beforeAll, describe, expect, it } from 'vitest';
import { ROBOT_MODELS } from '../src/robots/models';
import { ScenarioController } from '../src/scenario/controller';
import { buildFigureEightTargets, DEFAULT_FIGURE_EIGHT } from '../src/scenario/figureEight';
import { computePlan } from '../src/scenario/plan';
import { computeFinishTime, computeVelocityJumps, sampleTimeline } from '../src/scenario/timeline';
import { buildAlgorithms } from '../src/timeparam';

const SETTINGS = { intervalCount: 100, waypointSampleCount: 40 };
const NAMES = buildAlgorithms(SETTINGS).map((algorithm) => algorithm.name);
const MODEL = ROBOT_MODELS[0]!;
const REPLAN_TIME = 1.2;

async function runReplanScenario(): Promise<ScenarioController> {
  const controller = new ScenarioController(MODEL, NAMES.length, async (requests) =>
    requests.map((request) => computePlan(SETTINGS, request)),
  );
  await controller.planFromRest(buildFigureEightTargets(MODEL, DEFAULT_FIGURE_EIGHT).joints);
  const shifted = { ...DEFAULT_FIGURE_EIGHT, offset: [0, 0.05, 0.08] as const, tilt: 0.4 };
  await controller.replanAt(REPLAN_TIME, buildFigureEightTargets(MODEL, shifted).joints);
  return controller;
}

describe('replanning while moving', () => {
  let controller: ScenarioController;

  beforeAll(async () => {
    controller = await runReplanScenario();
  });

  it('should give every algorithm a plan', () => {
    const errors = controller
      .getTimelines()
      .flatMap((timeline, index) => (timeline.at(-1)?.plan.error ? [NAMES[index]] : []));

    expect(errors).toEqual([]);
  });

  it.each([
    'TOPP-RA',
    'Convex optimization',
    'Numerical integration',
    'ISP',
    'Jerk-limited (Ruckig-style)',
  ])('%s should keep the velocity it had', (name) => {
    const timeline = controller.getTimelines()[NAMES.indexOf(name)]!;

    expect(computeVelocityJumps(timeline)[0]).toBeLessThan(0.02);
  });

  it.each(['TOTG', 'IPTP'])('%s should restart from rest', (name) => {
    const timeline = controller.getTimelines()[NAMES.indexOf(name)]!;

    expect(sampleTimeline(timeline, REPLAN_TIME).velocity.every((value) => value === 0)).toBe(true);
  });

  it('should finish later than the replan', () => {
    controller.getTimelines().forEach((timeline) => {
      expect(computeFinishTime(timeline)).toBeGreaterThan(REPLAN_TIME);
    });
  });
});
