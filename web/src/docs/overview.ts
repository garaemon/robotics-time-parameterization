/** The background shared by every algorithm page, shown when no algorithm is chosen. */

import type { DocSection } from './types';

export interface AlgorithmFamily {
  readonly name: string;
  readonly description: string;
  readonly shortNames: readonly string[];
}

export const OVERVIEW_LEDE =
  'Each algorithm on the comparison page answers the same question in a different way: ' +
  'given where the robot must go, when should it be at each point? This page sets up the ' +
  'shared vocabulary. Every algorithm then has its own page with the derivation, the steps, ' +
  'live figures, and the papers behind it.';

export const OVERVIEW_SECTIONS: readonly DocSection[] = [
  {
    heading: 'The problem',
    body:
      '<p>A motion planner returns a path: joint angles $q(s)$ for a path coordinate $s$ ' +
      'from $0$ to $L$, with no times attached. Time parameterization chooses the timing ' +
      '$s(t)$, so that the trajectory $q(s(t))$ reaches the end as early as possible, or ' +
      'as smoothly as possible, while every joint stays within its limits:</p>' +
      '$$|\\dot q_j| \\le \\dot q_{j,\\max}, \\qquad |\\ddot q_j| \\le \\ddot q_{j,\\max}, ' +
      '\\qquad |q_j^{(3)}| \\le q^{(3)}_{j,\\max}.$$' +
      '<p>The shape of the motion stays fixed; only its speed along the path changes. ' +
      'Some methods instead time the waypoints directly, and let the shape between ' +
      'them follow from the timing.</p>',
  },
  {
    heading: 'The phase plane',
    body:
      "<p>The chain rule gives $\\dot q = q'(s)\\,\\dot s$ and " +
      "$\\ddot q = q'(s)\\,\\ddot s + q''(s)\\,\\dot s^2$. With $x = \\dot s^2$ and " +
      '$u = \\ddot s$, the velocity and acceleration limits become linear inequalities in ' +
      '$(u, x)$, and the two variables are tied by $dx/ds = 2u$. Plotting the path speed ' +
      '$\\dot s$ against $s$ gives the <em>phase plane</em>. At each $s$, the limits allow ' +
      'only speeds below a ceiling, the <em>maximum velocity curve</em> (MVC). The travel ' +
      'time is $T = \\int_0^L ds / \\dot s$, so a faster timing is a curve that stays ' +
      'higher under the MVC.</p>' +
      '<p>The fastest curve accelerates as hard as allowed, brakes as hard as allowed, and ' +
      'touches the MVC where a limit is active. That bang-bang shape is why the time-optimal ' +
      'methods are jerky: the acceleration jumps between its extremes.</p>',
  },
];

export const ALGORITHM_FAMILIES: readonly AlgorithmFamily[] = [
  {
    name: 'Time-optimal along a path',
    description:
      'Solve the phase-plane problem exactly, up to a grid. They differ in how: reachability, ' +
      'convex optimization, or integration. TOTG first rounds the corners of the waypoint ' +
      'polyline and then solves the same problem on that path.',
    shortNames: ['TOPP-RA', 'Convex', 'NI', 'TOTG'],
  },
  {
    name: 'Waypoint timing heuristics',
    description:
      'Assign a duration to each segment between waypoints and stretch the durations until ' +
      'the limits hold at the waypoints. Simple and fast, and long the default in MoveIt.',
    shortNames: ['IPTP', 'ISP'],
  },
  {
    name: 'Jerk-limited',
    description:
      'Plan each joint with bounded jerk, so the acceleration ramps instead of jumping. ' +
      'Smooth enough for real hardware, at the cost of some speed.',
    shortNames: ['Jerk-limited'],
  },
  {
    name: 'Fixed-shape baselines',
    description:
      'Keep one textbook speed curve along the path and only stretch its duration. ' +
      'Easy to analyze and smooth, but the hardest point of the path sets the pace everywhere.',
    shortNames: ['Min-jerk', 'Trapezoid'],
  },
];
