import { describe, expect, it } from 'vitest';
import {
  DEFAULT_PLAYGROUND_LIMITS,
  DEFAULT_PLAYGROUND_WAYPOINTS,
  findNearestWaypoint,
  insertWaypoint,
  moveWaypoint,
  removeWaypoint,
  runPlayground,
  computePeakUsage,
  sampleRun,
  type PlaygroundLimits,
} from '../src/playground/model';
import { buildAlgorithms } from '../src/timeparam';

const SETTINGS = { intervalCount: 100, waypointSampleCount: 40 };
const SQUARE = [
  [0, 0],
  [1, 0],
  [1, 1],
];

describe('waypoint editing', () => {
  it('should insert a point into the nearest segment', () => {
    expect(insertWaypoint(SQUARE, [1.1, 0.5])).toEqual([
      [0, 0],
      [1, 0],
      [1.1, 0.5],
      [1, 1],
    ]);
  });

  it('should append a point beyond the last waypoint', () => {
    expect(insertWaypoint(SQUARE, [1, 2]).at(-1)).toEqual([1, 2]);
  });

  it('should prepend a point before the first waypoint', () => {
    expect(insertWaypoint(SQUARE, [-1, 0])[0]).toEqual([-1, 0]);
  });

  it('should move one point without touching the input', () => {
    const moved = moveWaypoint(SQUARE, 1, [2, 0]);

    expect([moved[1], SQUARE[1]]).toEqual([
      [2, 0],
      [1, 0],
    ]);
  });

  it('should remove a point', () => {
    expect(removeWaypoint(SQUARE, 1)).toEqual([
      [0, 0],
      [1, 1],
    ]);
  });

  it('should keep at least two points', () => {
    expect(removeWaypoint(SQUARE.slice(0, 2), 0)).toHaveLength(2);
  });

  it('should find the point within the radius', () => {
    expect(findNearestWaypoint(SQUARE, [0.95, 0.05], 0.1)).toBe(1);
  });

  it('should find nothing outside the radius', () => {
    expect(findNearestWaypoint(SQUARE, [0.5, 0.5], 0.1)).toBeUndefined();
  });
});

describe('running every algorithm', () => {
  const runs = runPlayground(
    buildAlgorithms(SETTINGS),
    DEFAULT_PLAYGROUND_WAYPOINTS,
    DEFAULT_PLAYGROUND_LIMITS,
  );

  it('should give every algorithm a trajectory', () => {
    expect(runs.filter((run) => run.error !== undefined)).toEqual([]);
  });

  it('should start every trajectory at the first waypoint', () => {
    const starts = runs.map((run) => run.samples[0]?.position);

    expect(starts).toEqual(runs.map(() => DEFAULT_PLAYGROUND_WAYPOINTS[0]));
  });

  it('should slow down when the velocity limit drops', () => {
    const slow: PlaygroundLimits = {
      ...DEFAULT_PLAYGROUND_LIMITS,
      velocity: DEFAULT_PLAYGROUND_LIMITS.velocity.map((value) => value / 2),
    };
    const algorithms = buildAlgorithms(SETTINGS).slice(0, 1);

    const [fast] = runPlayground(
      algorithms,
      DEFAULT_PLAYGROUND_WAYPOINTS,
      DEFAULT_PLAYGROUND_LIMITS,
    );
    const [halved] = runPlayground(algorithms, DEFAULT_PLAYGROUND_WAYPOINTS, slow);

    expect(halved!.duration).toBeGreaterThan(1.2 * fast!.duration);
  });

  it('should report an error instead of throwing on repeated waypoints', () => {
    const repeated = [
      [0, 0],
      [0, 0],
    ];

    const failed = runPlayground(buildAlgorithms(SETTINGS), repeated, DEFAULT_PLAYGROUND_LIMITS);

    expect(failed).toHaveLength(9);
  });

  it('should report TOPP-RA reaching but not exceeding the velocity limit', () => {
    const usage = computePeakUsage(runs[0]!, DEFAULT_PLAYGROUND_LIMITS);

    expect(usage.velocity).toBeGreaterThan(0.95);
    expect(usage.velocity).toBeLessThan(1.01);
  });

  it('should hold the last state after a run ends', () => {
    const run = runs[0]!;

    expect(sampleRun(run, run.duration + 5)).toBe(run.samples.at(-1));
  });

  it('should keep the phase profile of a path-based algorithm', () => {
    expect(runs[0]!.phaseProfile?.grid.length).toBeGreaterThan(100);
  });

  it('should have no phase profile for a waypoint method', () => {
    expect(runs.find((run) => run.name === 'IPTP')!.phaseProfile).toBeUndefined();
  });
});
