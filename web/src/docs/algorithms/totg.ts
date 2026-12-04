import type { AlgorithmDoc } from '../types';

export const TOTG_DOC: AlgorithmDoc = {
  slug: 'totg',
  shortName: 'TOTG',
  overview:
    'TOTG, MoveIt’s default time parameterization, turns a list of waypoints into a ' +
    'path it can time exactly. It joins the waypoints with straight lines, rounds each ' +
    'corner with a small circular arc, and then finds the fastest timing along that path ' +
    'by integration in the phase plane. The result is time-optimal for its own path, which ' +
    'cuts the corners instead of passing through the waypoints.',
  sections: [
    {
      heading: 'Lines and arcs instead of a spline',
      body:
        '<p>A planner returns waypoints $q_0, \\dots, q_n$, not a smooth path. The straight ' +
        'lines between them have a kink at every waypoint, where the robot would have to ' +
        'stop. Kunz and Stilman replace each corner with a circular arc that is tangent to ' +
        'both lines and stays within a distance $\\delta$ of the waypoint. For a turn by ' +
        'the angle $\\alpha$ between the two lines, the arc starts at the distance</p>' +
        '$$\\ell = \\min\\left( \\frac{|q_i - q_{i-1}|}{2}, \\; \\frac{|q_{i+1} - q_i|}{2}, \\; ' +
        '\\frac{\\delta \\sin(\\alpha/2)}{1 - \\cos(\\alpha/2)} \\right)$$' +
        '<p>before the corner and has the radius $r = \\ell / \\tan(\\alpha/2)$. The halves in ' +
        'the first two terms keep neighboring arcs from overlapping. The resulting path ' +
        '$q(s)$, parameterized by arc length $s \\in [0, L]$, has a continuous tangent, so ' +
        'the robot can move through the corners without stopping.</p>',
    },
    {
      heading: 'A simple phase plane',
      body:
        '<p>Lines and arcs make the $(u, x)$ constraints of TOPP-RA especially simple. ' +
        "On a line, $q''(s) = 0$, so each acceleration limit only bounds $u$, and the " +
        'maximum velocity curve (MVC) is the flat cap from the velocity limits:</p>' +
        "$$x \\le \\min_j \\frac{\\dot q_{j,\\max}^2}{q_j'(s)^2}.$$" +
        "<p>On an arc, $q'' = n / r$, where $n$ is the unit normal toward the center, so the " +
        "acceleration limits also cap $x$. Where the tangent component $q_j'$ of joint $j$ " +
        'vanishes, the $u$ term drops out and that joint alone gives ' +
        '$x \\le \\ddot q_{j,\\max} r / |n_j|$, which is $\\ddot q_{j,\\max} r$ for the ' +
        'two-joint arm on this page. Elsewhere the cap comes from the same exact two-variable ' +
        'LP as on the TOPP-RA page. The MVC dips ' +
        'at every arc, and the tighter the arc, the deeper the dip. Where a line meets an ' +
        "arc, $q''$ jumps, so the MVC jumps too.</p>",
    },
    {
      heading: 'Integration with switch points',
      body:
        '<p>On this path, TOTG runs the classical numerical integration: accelerate at full ' +
        'strength forward, brake at full strength backward, and leave the MVC only at switch ' +
        'points. Kunz and Stilman show where the switch points can be on such a path: at the ' +
        'jumps of the MVC between lines and arcs, and at points where the acceleration ' +
        'limit curve is tangent to the braking direction or not differentiable. They also ' +
        'treat the velocity limit curve separately, so the profile can slide along it ' +
        'instead of switching back and forth. Because the candidates are known, the ' +
        'original finds the switch points analytically and integrates only from them; this ' +
        'demo skips that search, as the steps below show.</p>' +
        '<p>The robot must start and end at rest. That suits a planner that hands over one ' +
        'complete motion, but a replan in mid-motion restarts from zero speed, which is why ' +
        'the commanded speed jumps.</p>',
    },
  ],
  steps: [
    'Join the waypoints with straight lines, and replace each corner with a circular arc ' +
      'tangent to both lines, at most $\\delta$ away from the waypoint.',
    'Place the grid on the line-and-arc path, as in the shared setup, with every line-arc ' +
      'boundary as a grid point.',
    'Run this demo’s NI on that grid from rest to rest: compute the stage MVC, start ' +
      'accelerating and braking curves from every grid point on it and from both ends, and ' +
      'take their lower envelope.',
    'Convert the speeds into times with $t_{i+1} - t_i = 2\\Delta_i / (\\sqrt{x_i} + \\sqrt{x_{i+1}})$.',
  ],
  implementation: [
    'TOTG receives the raw waypoints and builds its own path; it ignores the spline of the ' +
      'shared setup. IPTP and ISP, by contrast, receive 50 points sampled along the spline.',
    'For waypoint $q_i$, let $d_{\\text{in}}$ and $d_{\\text{out}}$ be the unit directions ' +
      'of the lines into and out of it, with $\\cos\\alpha = d_{\\text{in}} \\cdot ' +
      'd_{\\text{out}}$. A corner with $\\cos\\alpha > 1 - 10^{-9}$ gets no arc, and the ' +
      'line runs straight through it as one piece, with no breakpoint at that waypoint. ' +
      'A corner with $\\cos\\alpha < -1 + 10^{-9}$, a ' +
      'full reversal, cannot be blended, and the run fails with an error.',
    'Otherwise the arc uses $\\ell$ and $r$ from above, with $\\delta = 0.1$ rad in ' +
      'joint space; MoveIt’s default path tolerance is also 0.1. Its center is ' +
      '$c = q_i + \\frac{r}{\\cos(\\alpha/2)} \\frac{d_{\\text{out}} - d_{\\text{in}}}' +
      '{|d_{\\text{out}} - d_{\\text{in}}|}$, and it starts at ' +
      '$p = q_i - \\ell\\, d_{\\text{in}}$.',
    'With $e_x = (p - c) / r$ and $e_y = d_{\\text{in}}$, the arc is ' +
      '$q(\\sigma) = c + r(\\cos(\\sigma / r)\\, e_x + \\sin(\\sigma / r)\\, e_y)$ for ' +
      '$\\sigma \\in [0, r\\alpha]$. Straight lines join $q_0$, the arc starts and ends, ' +
      "and $q_n$. Both kinds of piece have $|q'| = 1$, so $s$ is true arc length.",
    'The grid follows the shared setup on the overview page, on this path: $N = 100$ ' +
      'uniform intervals over its own length $L$, merged with every line-arc boundary, and ' +
      'at least 8 intervals for each short piece. Without that minimum, an arc far shorter ' +
      'than one uniform interval gets one or two intervals, and the integration fails on ' +
      'the turning tangent.',
    'The timing reuses this demo’s NI, described on its page: curves start from every grid ' +
      'point on the MVC instead of from exactly located switch points.',
    'Limits hold at the grid points, so on an arc the acceleration can exceed its limit by ' +
      'a fraction of a percent between them.',
    'Like MoveIt, it assumes the robot starts at rest and ignores the current velocity. ' +
      'After a replan in mid-motion, the commanded speed jumps to zero, and the playback ' +
      'can exceed the limits by up to about 1.1 times.',
  ],
  strengths: [
    'Time-optimal on its own path, and here even faster than TOPP-RA on the spline, ' +
      'because cutting the corners makes the path shorter.',
    'Robust: lines and arcs keep the phase plane simple, so the original finds its switch ' +
      'points analytically. This demo skips that search and uses the brute-force grid NI.',
    'Fast, and the default in MoveIt 2, so it is tested on many robots.',
    'The maximum deviation $\\delta$ gives direct control over how far the motion may ' +
      'stray from the waypoints.',
  ],
  weaknesses: [
    'Rest to rest only: it cannot continue a motion that is already running, so it is a ' +
      'poor fit for replanning or teleoperation.',
    'Does not pass through the intermediate waypoints. A planner that relies on them, for ' +
      'example to avoid an obstacle near a corner, must keep $\\delta$ small.',
    'Bang-bang, and the curvature jumps where lines meet arcs, so jerk is unbounded.',
    'Handles only joint velocity and acceleration limits, not torque.',
  ],
  useWhen:
    'You time the output of a sampling-based planner in ROS, the robot starts and stops at ' +
    'rest, and passing within a small distance of each waypoint is good enough. Add a jerk ' +
    'limiting stage, such as MoveIt’s Ruckig smoothing, when the motion must be smooth.',
  figureGuide:
    'TOTG follows its own path, so the joint-space curve runs along straight lines and turns ' +
    'through small arcs near the middle waypoints, while the muted TOPP-RA curve follows the ' +
    'spline through them. The dots, every 0.25 s, bunch up at the arcs, where TOTG slows ' +
    'down. In the phase plane, TOTG has its own dashed MVC: flat along each line, with a ' +
    'deep dip at each of the two arcs. The profile rides the flat cap, brakes into each ' +
    'arc, and accelerates out. The line-and-arc path is about 4% shorter than the spline, ' +
    'so TOTG finishes in 6.05 s against 6.50 s for TOPP-RA. The velocity and acceleration charts show the ' +
    'usual bang-bang shape within the dashed limits.',
  references: [
    {
      citation:
        'T. Kunz and M. Stilman, "Time-optimal trajectory generation for path following ' +
        'with bounded acceleration and velocity," Robotics: Science and Systems (RSS), 2012.',
      url: 'https://www.roboticsproceedings.org/rss08/p27.pdf',
    },
    {
      citation: 'MoveIt 2 documentation: time parameterization tutorial.',
      url: 'https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html',
    },
  ],
};
