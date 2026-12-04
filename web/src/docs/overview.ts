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
      "<p>A prime means a derivative along the path, $q' = dq/ds$, and a dot means a " +
      'derivative in time. ' +
      "The chain rule gives $\\dot q = q'(s)\\,\\dot s$ and " +
      "$\\ddot q = q'(s)\\,\\ddot s + q''(s)\\,\\dot s^2$. With $x = \\dot s^2$ and " +
      '$u = \\ddot s$, the velocity and acceleration limits become linear inequalities in ' +
      '$(u, x)$, and the two variables are tied by $dx/ds = 2u$:</p>' +
      "$$q_j'(s)^2\\,x \\le \\dot q_{j,\\max}^2, \\qquad " +
      "-\\ddot q_{j,\\max} \\le q_j'(s)\\,u + q_j''(s)\\,x \\le \\ddot q_{j,\\max}, " +
      '\\qquad x \\ge 0.$$' +
      '<p>Plotting the path speed $\\dot s = \\sqrt{x}$ against $s$ gives the ' +
      '<em>phase plane</em>; the figures on these pages plot $\\dot s$, not $x$. At each ' +
      '$s$, the limits allow only speeds below a ceiling, the <em>maximum velocity curve</em> ' +
      '(MVC): the largest $x$ that meets the velocity limits and still leaves some $u$ that ' +
      'meets every acceleration limit. The travel ' +
      'time is $T = \\int_0^L ds / \\dot s$, so a faster timing is a curve that stays ' +
      'higher under the MVC.</p>' +
      '<p>The fastest curve accelerates as hard as allowed, brakes as hard as allowed, and ' +
      'touches the MVC where a limit is active. That bang-bang shape is why the time-optimal ' +
      'methods are jerky: the acceleration jumps between its extremes.</p>',
  },
  {
    heading: 'Shared setup of the live figures',
    body:
      '<p>Every algorithm page runs its method on the same two-joint problem, and every ' +
      'detail below holds unless a page says otherwise.</p>' +
      '<ul>' +
      '<li><strong>Problem.</strong> Waypoints $(-1.6, -0.9)$, $(-0.6, 0.9)$, $(0.5, -0.7)$, ' +
      '$(1.6, 0.8)$ rad, which the reader can drag. Each joint has velocity limit 1 rad/s, ' +
      'acceleration limit 2 rad/s², and jerk limit 10 rad/s³. By default the robot starts and ' +
      'ends at rest.</li>' +
      '<li><strong>Path.</strong> A cubic spline through the waypoints $p_0, \\dots, p_n$, one ' +
      'per joint, with knots at the cumulative Euclidean distances in joint space: ' +
      '$s_0 = 0$ and $s_{k+1} = s_k + \\lVert p_{k+1} - p_k \\rVert$. So $s$ runs from $0$ to ' +
      'the total chord length $L = s_n$, which is close to but not equal to the arc length, ' +
      "and $|q'(s)|$ is close to but not exactly 1. The spline is <em>natural</em>: " +
      "$q''(0) = q''(L) = 0$. When the robot already moves at the start, the start " +
      "condition becomes $q'(0) = v_0 / \\lVert v_0 \\rVert$ for the start joint velocity $v_0$ " +
      'instead, and the end stays natural. Consecutive waypoints must differ.</li>' +
      '<li><strong>Grid.</strong> The path-based methods use $N = 100$ uniform intervals (the comparison page lets the ' +
      'reader change $N$; the figures here always use 100) on ' +
      "$[0, L]$, merged with the <em>breakpoints</em> of the path, where $q''$ may jump: the " +
      'spline knots, or the line and arc ends of a TOTG path. A path piece between two ' +
      'breakpoints that has fewer than 7 uniform points strictly inside it gets 8 equal ' +
      'intervals of its own, merged with the uniform points. Grid points closer than $10^{-9} \\max(L, 1)$ are merged. ' +
      'At a breakpoint, a constraint row uses the derivatives of the piece that the ' +
      'interval at hand lies in.</li>' +
      '<li><strong>Start speed.</strong> A start joint velocity $v_0$ becomes the path speed ' +
      "$\\dot s_0 = \\max\\bigl(q'(0) \\cdot v_0 / \\lVert q'(0) \\rVert^2, 0\\bigr)$, " +
      'its projection onto the path.</li>' +
      '<li><strong>Playback.</strong> A path-based result is a squared path speed $x_i$ at each grid ' +
      'point. Between grid points, $\\ddot s = (x_{i+1} - x_i) / (2\\Delta_i)$ is constant, so ' +
      '$s(t)$ is quadratic and the interval takes ' +
      '$2\\Delta_i / (\\sqrt{x_i} + \\sqrt{x_{i+1}})$. The joints follow $q(s(t))$ on the ' +
      "path, with $\\dot q = q'\\dot s$ and $\\ddot q = q'\\ddot s + q''\\dot s^2$. Two " +
      'consecutive zero speeds would take forever, so a profile that stops inside the path ' +
      'is reported as a failure.</li>' +
      '<li><strong>Charts.</strong> Velocity and acceleration come from the trajectory. Jerk ' +
      'is the finite difference of the acceleration sampled at 100 Hz, clipped at 3 times ' +
      'the limit.</li>' +
      '<li><strong>Ratings.</strong> The ratings at the top of each page, and ratios such as ' +
      '"about 3x slower", come from the comparison page: a 6-axis arm tracing a figure ' +
      'eight with 16 waypoints. The two-joint figures here can give different ratios.</li>' +
      '</ul>',
  },
];

export const ALGORITHM_FAMILIES: readonly AlgorithmFamily[] = [
  {
    name: 'Time-optimal along a path',
    description:
      'These methods solve the phase-plane problem exactly, up to a grid. They differ in how: ' +
      'reachability, ' +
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
