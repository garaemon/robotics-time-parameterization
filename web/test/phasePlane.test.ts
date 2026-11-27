import { describe, expect, it } from 'vitest';
import { TimeOptimalTrajectoryGeneration } from '../src/timeparam/algorithms/totg';
import { CircularBlendPath } from '../src/timeparam/path';
import { buildPathGrid, MIN_PIECE_INTERVAL_COUNT } from '../src/timeparam/phasePlane';

// The corner at the third waypoint turns by about 160 degrees, so its blend arc
// is far shorter than a uniform grid interval.
const SHARP_CORNER_WAYPOINTS = [
  [-1.6, -0.9],
  [-0.6, 2.0],
  [0.0, -1.8],
  [0.5, -0.7],
  [1.6, 0.8],
];

describe('path grid', () => {
  it('should split every short piece', () => {
    const path = new CircularBlendPath(SHARP_CORNER_WAYPOINTS, 0.1);
    const grid = buildPathGrid(path, 100);

    const counts = path.breakpoints
      .slice(1)
      .map(
        (end, index) =>
          grid.filter((value) => value > path.breakpoints[index]! && value <= end).length,
      );

    expect(Math.min(...counts)).toBeGreaterThanOrEqual(MIN_PIECE_INTERVAL_COUNT);
  });

  it('should let TOTG pass a sharp corner on a coarse grid', () => {
    const limits = { velocity: [2, 2], acceleration: [2, 2] };

    const result = new TimeOptimalTrajectoryGeneration(0.1, 100).parameterize({
      waypoints: SHARP_CORNER_WAYPOINTS,
      limits,
    });

    expect(Number.isFinite(result.trajectory.duration)).toBe(true);
  });
});
