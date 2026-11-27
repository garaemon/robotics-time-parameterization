/**
 * Golden test: the TypeScript port must reproduce the Python library.
 *
 * Regenerate the fixture with
 *   uv run python -m timeparam.golden web/test/fixtures/golden.json
 */

import { describe, expect, it } from 'vitest';
import golden from './fixtures/golden.json';
import { buildAlgorithms } from '../src/timeparam';
import { JerkLimitedWaypoints } from '../src/timeparam/algorithms/jerkLimited';
import type { Problem } from '../src/timeparam/problem';

interface GoldenResult {
  algorithm: string;
  duration: number;
  times: number[];
  positions: number[][];
  velocities: number[][];
  accelerations: number[][];
  grid?: number[];
  squaredSpeeds?: number[];
}

interface GoldenCase {
  name: string;
  problem: {
    waypoints: number[][];
    velocity: number[];
    acceleration: number[];
    jerk: number[];
    initialVelocity: number[];
    initialAcceleration: number[];
  };
  results: GoldenResult[];
}

/** Relative tolerance on the duration and the sampled states per algorithm. */
const TOLERANCES: Record<string, number> = {
  // The barrier method and Clarabel stop at different solver accuracies.
  'Convex optimization': 1e-5,
};
const DEFAULT_TOLERANCE = 1e-9;

function buildProblem(input: GoldenCase['problem']): Problem {
  return {
    waypoints: input.waypoints,
    limits: { velocity: input.velocity, acceleration: input.acceleration, jerk: input.jerk },
    initialVelocity: input.initialVelocity,
    initialAcceleration: input.initialAcceleration,
  };
}

function computeLargestError(actual: number[][], expected: number[][]): number {
  let largest = 0;
  expected.forEach((row, index) => {
    row.forEach((value, joint) => {
      const error = Math.abs((actual[index]?.[joint] ?? Number.NaN) - value);
      largest = Math.max(largest, Number.isNaN(error) ? Infinity : error);
    });
  });
  return largest;
}

function computeScale(rows: number[][]): number {
  return Math.max(1, ...rows.flat().map(Math.abs));
}

// The page shows only the pass-through planner, but the port keeps both.
const algorithms = [
  ...buildAlgorithms({
    intervalCount: golden.settings.intervalCount,
    waypointSampleCount: golden.settings.waypointSampleCount,
  }),
  new JerkLimitedWaypoints(),
];

describe.each(golden.cases as GoldenCase[])('$name', (goldenCase) => {
  const problem = buildProblem(goldenCase.problem);

  describe.each(goldenCase.results)('$algorithm', (expected) => {
    const algorithm = algorithms.find((candidate) => candidate.name === expected.algorithm);
    const tolerance = TOLERANCES[expected.algorithm] ?? DEFAULT_TOLERANCE;
    const result = algorithm?.parameterize(problem);

    it('should be ported', () => {
      expect(algorithm).toBeDefined();
    });

    it('should match the duration', () => {
      expect(Math.abs((result?.trajectory.duration ?? NaN) - expected.duration)).toBeLessThan(
        tolerance * expected.duration,
      );
    });

    it.each(['positions', 'velocities', 'accelerations'] as const)(
      'should match the sampled %s',
      (field) => {
        const samples = expected.times.map((time) => {
          const state = result?.trajectory.sample(time);
          if (field === 'positions') {
            return state?.position ?? [];
          }
          return (field === 'velocities' ? state?.velocity : state?.acceleration) ?? [];
        });
        const expectedRows = expected[field];
        // Accelerations jump at grid points, where a sample can fall on either side.
        const bound = field === 'accelerations' ? 50 * tolerance + 1e-6 : tolerance;
        expect(computeLargestError(samples, expectedRows)).toBeLessThan(
          bound * computeScale(expectedRows),
        );
      },
    );
  });
});
