import { describe, expect, it } from 'vitest';
import {
  DEFAULT_PLAYGROUND_LIMITS,
  DEFAULT_PLAYGROUND_WAYPOINTS,
  runPlayground,
} from '../src/playground/model';
import { buildProfileChartData } from '../src/playground/profileCharts';
import { buildAlgorithms } from '../src/timeparam';

const [toppra, iptp] = runPlayground(
  buildAlgorithms({ intervalCount: 100, waypointSampleCount: 50 }).filter((algorithm) =>
    ['TOPP-RA', 'IPTP'].includes(algorithm.name),
  ),
  DEFAULT_PLAYGROUND_WAYPOINTS,
  DEFAULT_PLAYGROUND_LIMITS,
);
const ENTRIES = [
  { label: 'TOPP-RA', color: 'red', run: toppra! },
  { label: 'IPTP', color: 'blue', run: iptp! },
];

describe('profile chart data', () => {
  const data = buildProfileChartData(ENTRIES, DEFAULT_PLAYGROUND_LIMITS, 0);

  it('should span the longest run', () => {
    expect(data.velocity.times.at(-1)).toBeCloseTo(Math.max(toppra!.duration, iptp!.duration));
  });

  it('should hold zero acceleration after a run ends', () => {
    const shorter = toppra!.duration < iptp!.duration ? 0 : 1;

    expect(data.acceleration.series[shorter]!.values.at(-1)).toBe(0);
  });

  it('should cut jerk off at three times the limit', () => {
    const peak = Math.max(
      ...data.jerk.series.flatMap((entry) =>
        entry.values.filter((value): value is number => value !== null).map(Math.abs),
      ),
    );

    expect(peak).toBeLessThanOrEqual(3 * DEFAULT_PLAYGROUND_LIMITS.jerk[0]!);
  });

  it('should draw the limit of the chosen joint', () => {
    expect(data.velocity.limit).toBe(DEFAULT_PLAYGROUND_LIMITS.velocity[0]);
  });
});
