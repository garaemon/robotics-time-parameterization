/** Per-algorithm colors and notes shown in the UI. */

/**
 * Categorical slots 1-7 of the dataviz reference palette, dark-mode steps.
 * The order is the colorblind-safety mechanism: adjacent slots stay apart
 * under simulated color vision deficiency, so keep it fixed.
 */
export const SERIES_COLORS: readonly string[] = [
  '#3987e5',
  '#d95926',
  '#199e70',
  '#c98500',
  '#d55181',
  '#0ca30c',
  '#9085e9',
];

export interface AlgorithmNote {
  readonly shortName: string;
  readonly family: string;
  /** What to look for in the demo. */
  readonly note: string;
  /** True when the algorithm cannot continue a nonzero start velocity. */
  readonly restOnly: boolean;
}

/** Notes in the order of buildAlgorithms(). */
export const ALGORITHM_NOTES: readonly AlgorithmNote[] = [
  {
    shortName: 'TOPP-RA',
    family: 'Path-based, time-optimal',
    note: 'Reachability analysis on the spline path. Bang-bang acceleration, so jerk spikes.',
    restOnly: false,
  },
  {
    shortName: 'Convex',
    family: 'Path-based, time-optimal',
    note: 'The same optimum as TOPP-RA, solved as a convex program. Slowest to compute.',
    restOnly: false,
  },
  {
    shortName: 'NI',
    family: 'Path-based, time-optimal',
    note: 'Phase-plane integration. Matches TOPP-RA as the grid gets finer.',
    restOnly: false,
  },
  {
    shortName: 'TOTG',
    family: 'Waypoint blends, time-optimal',
    note: 'Straight lines with circular blends, so the hand cuts corners. Starts from rest only.',
    restOnly: true,
  },
  {
    shortName: 'IPTP',
    family: 'Waypoint timing',
    note: 'Checks limits only at waypoints; the quintic between them can overshoot. Rest only.',
    restOnly: true,
  },
  {
    shortName: 'ISP',
    family: 'Waypoint timing',
    note: 'Clamped cubic spline in time. Continues the start velocity, but not time-optimal.',
    restOnly: false,
  },
  {
    shortName: 'Jerk-limited',
    family: 'Online, jerk-limited',
    note: 'Ruckig-style S-curves with bounded jerk. Stops at every waypoint, like Ruckig without waypoint support.',
    restOnly: false,
  },
];
