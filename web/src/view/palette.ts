/** Per-algorithm notes shown in the UI. Colors live in style.css as --series-N. */

export type Rating = 'good' | 'fair' | 'poor';

export interface RatedCell {
  readonly rating: Rating;
  readonly text: string;
}

export interface AlgorithmNote {
  readonly shortName: string;
  readonly fullName: string;
  /** One plain sentence a newcomer can repeat to a friend. */
  readonly plain: string;
  /** How the method works, with its terms of art. */
  readonly detail: string;
  /** True when the algorithm cannot continue a nonzero start velocity. */
  readonly restOnly: boolean;
  readonly speed: RatedCell;
  readonly smoothness: RatedCell;
  readonly limits: RatedCell;
  readonly replan: RatedCell;
  readonly compute: RatedCell;
  /** How it does when a new target streams in every 50 ms. */
  readonly teleoperation: RatedCell;
}

const FASTEST: RatedCell = { rating: 'good', text: 'Fastest (time-optimal)' };
const JERKY: RatedCell = { rating: 'poor', text: 'Jerky' };
const WITHIN: RatedCell = { rating: 'good', text: 'Within' };
const KEEPS_GOING: RatedCell = { rating: 'good', text: 'Keeps its speed' };
const STOPS: RatedCell = { rating: 'poor', text: 'Speed jumps to 0' };

/** Notes in the order of buildAlgorithms(). */
export const ALGORITHM_NOTES: readonly AlgorithmNote[] = [
  {
    shortName: 'TOPP-RA',
    fullName: 'Time-Optimal Path Parameterization by Reachability Analysis',
    plain:
      'Finds the fastest timing along the smooth path by speeding up and braking as hard as the limits allow.',
    detail:
      'Works backward to find which speeds can still stop in time, then forward, always taking the largest safe acceleration. The acceleration switches between its extremes (bang-bang), so jerk spikes.',
    restOnly: false,
    speed: FASTEST,
    smoothness: JERKY,
    limits: WITHIN,
    replan: KEEPS_GOING,
    compute: { rating: 'good', text: 'Fast' },
    teleoperation: {
      rating: 'fair',
      text: 'Follows closely, but shakes and its speed jumps a little',
    },
  },
  {
    shortName: 'Convex',
    fullName: 'Convex optimization (Verscheure et al.)',
    plain:
      'Gets the same fastest timing as TOPP-RA by handing the problem to a general optimization solver.',
    detail:
      'Writes the travel time as a convex function of the squared path speed and minimizes it under the limits. Any convex solver works; here a log-barrier method.',
    restOnly: false,
    speed: FASTEST,
    smoothness: JERKY,
    limits: WITHIN,
    replan: KEEPS_GOING,
    compute: { rating: 'poor', text: 'Slowest' },
    teleoperation: {
      rating: 'fair',
      text: 'Like TOPP-RA, and uses half the 50 ms budget to compute',
    },
  },
  {
    shortName: 'NI',
    fullName: 'Numerical integration in the phase plane',
    plain:
      'The classic way to the fastest timing: accelerate fully forward, brake fully backward, take whichever is lower.',
    detail:
      'Integrates maximum-acceleration and maximum-deceleration curves in the phase plane and keeps their lower envelope. Matches TOPP-RA as the grid gets finer.',
    restOnly: false,
    speed: FASTEST,
    smoothness: JERKY,
    limits: WITHIN,
    replan: KEEPS_GOING,
    compute: { rating: 'good', text: 'Fast' },
    teleoperation: { rating: 'fair', text: 'Like TOPP-RA' },
  },
  {
    shortName: 'TOTG',
    fullName: 'Time-Optimal Trajectory Generation (MoveIt default)',
    plain:
      'Joins the waypoints with straight lines and small arcs, then times that path as fast as possible.',
    detail:
      'Replaces each corner with a circular blend, so the hand cuts corners instead of following the spline. Like MoveIt, it assumes the robot starts at rest.',
    restOnly: true,
    speed: { rating: 'good', text: 'Fastest on its own path' },
    smoothness: JERKY,
    limits: { rating: 'fair', text: 'Up to about 1.1x after a replan' },
    replan: STOPS,
    compute: { rating: 'good', text: 'Fast' },
    teleoperation: { rating: 'poor', text: 'Restarts from rest on every command, lags 3x behind' },
  },
  {
    shortName: 'IPTP',
    fullName: 'Iterative Parabolic Time Parameterization (older MoveIt)',
    plain:
      'Stretches the time between waypoints until the limits hold at the waypoints, ignoring what happens between them.',
    detail:
      'Checks finite-difference accelerations only at waypoints. The quintic curve a controller draws between them overshoots the acceleration limit. Assumes a rest start.',
    restOnly: true,
    speed: { rating: 'fair', text: 'Fast, but only by breaking limits' },
    smoothness: JERKY,
    limits: { rating: 'poor', text: 'Breaks acceleration (2.5-4x), velocity slightly' },
    replan: STOPS,
    compute: { rating: 'good', text: 'Fastest' },
    teleoperation: { rating: 'poor', text: 'Restarts from rest, lags, and breaks acceleration' },
  },
  {
    shortName: 'ISP',
    fullName: 'Iterative Spline Parameterization (MoveIt)',
    plain:
      'Fits a smooth curve through the waypoints in time and stretches it until the limits hold.',
    detail:
      'Fits a clamped cubic spline in time and lengthens segments until the knot accelerations fit. Acceleration is continuous, so jerk is moderate. Not time-optimal.',
    restOnly: false,
    speed: { rating: 'fair', text: 'About 10% slower' },
    smoothness: { rating: 'fair', text: 'Moderate' },
    limits: WITHIN,
    replan: KEEPS_GOING,
    compute: { rating: 'good', text: 'Fast' },
    teleoperation: { rating: 'fair', text: 'Smooth, but lags the most' },
  },
  {
    shortName: 'Jerk-limited',
    fullName: 'Jerk-limited S-curves through waypoints (Ruckig-style)',
    plain:
      'Also limits jerk, so the motion is smooth and gentle. It keeps moving through a waypoint at the TOPP-RA speed or a fraction of it, and stops there when neither is reachable.',
    detail:
      'Plans S-shaped velocity profiles with bounded jerk from any state to any velocity, like Ruckig. The free Ruckig plans waypoints only through a cloud API, so this one borrows the TOPP-RA velocity at each waypoint, and lowers it or stops where the jerk limit cannot reach it.',
    restOnly: false,
    speed: { rating: 'fair', text: 'About 1.5x slower' },
    smoothness: { rating: 'good', text: 'Smooth' },
    limits: { rating: 'good', text: 'Within, jerk too' },
    replan: KEEPS_GOING,
    compute: { rating: 'good', text: 'Fast' },
    teleoperation: { rating: 'good', text: 'Follows nearly as closely, with no shaking' },
  },
  {
    shortName: 'Min-jerk',
    fullName: 'Quintic (minimum-jerk) time scaling, the textbook baseline',
    plain:
      'Moves along the same smooth path as TOPP-RA with one fixed, gentle speed curve, stretched until every limit holds.',
    detail:
      'Uses s(t) = L sigma(t/T) with sigma = 10t^3 - 15t^4 + 6t^5 (Flash and Hogan). Only the duration T is chosen, so the hardest point of the path sets the pace everywhere. Starts and ends with zero velocity and acceleration.',
    restOnly: true,
    speed: { rating: 'poor', text: 'Slowest, about 3x' },
    smoothness: { rating: 'good', text: 'Smoothest' },
    limits: { rating: 'good', text: 'Within, jerk too' },
    replan: STOPS,
    compute: { rating: 'good', text: 'Fast' },
    teleoperation: { rating: 'poor', text: 'Restarts from rest on every command, lags 3x behind' },
  },
  {
    shortName: 'Trapezoid',
    fullName: 'Trapezoidal velocity time scaling (LSPB), the industrial baseline',
    plain:
      'Speeds up at a constant rate, cruises, then brakes, along the same path; the profile most robot controllers use.',
    detail:
      'Uses a trapezoidal path speed: constant acceleration, cruise, constant deceleration. The blend length is picked for the shortest time. The acceleration steps at the corners of the trapezoid, so jerk is unbounded there.',
    restOnly: true,
    speed: { rating: 'poor', text: 'About 1.8x slower' },
    smoothness: JERKY,
    limits: WITHIN,
    replan: STOPS,
    compute: { rating: 'good', text: 'Fast' },
    teleoperation: {
      rating: 'poor',
      text: 'Restarts from rest on every command, lags 3x behind, and shakes',
    },
  },
];
