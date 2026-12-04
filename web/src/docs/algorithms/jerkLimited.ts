import type { AlgorithmDoc } from '../types';

export const JERK_LIMITED_DOC: AlgorithmDoc = {
  slug: 'jerk-limited',
  shortName: 'Jerk-limited',
  overview:
    'This method bounds jerk as well as velocity and acceleration, so the acceleration ramps ' +
    'instead of jumping and the robot does not shake. Like Ruckig, it plans each joint in time ' +
    'with S-shaped velocity profiles and makes all joints arrive together. To keep moving ' +
    'through the waypoints, it borrows the TOPP-RA velocity at each one and lowers it, or ' +
    'stops there, when the jerk limit cannot reach it.',
  sections: [
    {
      heading: 'Why jerk does not fit the phase plane',
      body:
        '<p>The path methods work with the squared path speed $x = \\dot s^2$ and the path ' +
        'acceleration $u = \\ddot s$, where every velocity and acceleration limit is linear. ' +
        'Jerk adds one more derivative:</p>' +
        "$$q^{(3)} = q'(s)\\,s^{(3)} + 3\\,q''(s)\\,\\dot s\\,\\ddot s + q'''(s)\\,\\dot s^3, " +
        '\\qquad s^{(3)} = \\sqrt{x}\\,\\frac{du}{ds}.$$' +
        '<p>The product of $\\sqrt{x}$ and $du/ds$ makes the jerk limit non-convex in ' +
        '$(u, x)$, so the linear programs of TOPP-RA no longer apply. Online trajectory ' +
        'generation takes the other road: it drops the fixed path and plans each joint ' +
        'directly in time, from its current position, velocity and acceleration to a target ' +
        'state. Berscheid and Kröger solve that problem in closed form in their ' +
        'Ruckig library, fast enough to run in every control cycle.</p>',
    },
    {
      heading: 'One joint: the seven-phase S-curve',
      body:
        '<p>A jerk-limited joint moves in phases of constant jerk $+J$, $0$ or $-J$. ' +
        'Within a phase the state follows a cubic in time. A change of velocity is a ramp ' +
        'of the acceleration up to a peak, an optional hold at the peak, and a ramp back ' +
        'to zero. From acceleration $a_0$, a velocity gain $\\Delta v$ needs the peak</p>' +
        '$$a_p = \\sqrt{J\\,\\Delta v + a_0^2 / 2},$$' +
        '<p>and when $a_p$ would exceed the acceleration limit, the peak is clipped and ' +
        'the hold makes up the rest. A full move is three such pieces: speed up to a ' +
        'cruise velocity $v_p$, cruise, then change to the target velocity. That gives up ' +
        'to seven phases, the classic S-curve. The fastest move has the highest $v_p$ ' +
        'whose cruise time is still not negative: higher would overshoot the target.</p>',
    },
    {
      heading: 'Many joints, many waypoints',
      body:
        '<p>Each joint has its own fastest duration. The slowest joint sets the segment ' +
        'time $T$, and every other joint picks a lower cruise velocity so that it takes ' +
        'exactly $T$ as well. This <em>time synchronization</em> makes all joints reach ' +
        'the waypoint at the same instant. Between waypoints, though, each joint follows ' +
        'its own profile, so the joint-space curve is not the spline and bulges away from ' +
        'it. Only the waypoints themselves are hit exactly.</p>' +
        '<p>Stopping at every waypoint is simple but slow. Passing through needs a ' +
        'velocity for each waypoint, which plain online generation does not provide. ' +
        'This demo takes it from TOPP-RA: at the knot $s_k$ of the spline, the TOPP-RA ' +
        "motion has the joint velocity $v_k = q'(s_k)\\sqrt{x(s_k)}$. That velocity " +
        'respects the velocity limit and leaves room to stop at the end, but TOPP-RA ' +
        'ignores jerk, so the planner may have to lower it.</p>',
    },
  ],
  steps: [
    'Run TOPP-RA along the spline through the waypoints, and set the target velocity of each ' +
      "inner waypoint to $v_k = q'(s_k)\\sqrt{x(s_k)}$. The last waypoint gets zero.",
    'From the current state of every joint, plan the segment that stops at the next waypoint. ' +
      'Its duration is the fallback.',
    'For each scale $c$ in $1, 0.7, 0.5, 0.3, 0.15$, plan every joint to arrive at the ' +
      'waypoint with velocity $c\\,v_k$ and zero acceleration.',
    'Set $T$ to the slowest joint’s fastest time, and fit every other joint to exactly $T$ ' +
      'by lowering its cruise velocity. When some joint cannot hit $T$, lengthen $T$ by 1% ' +
      'and try again.',
    'Accept the first scale whose synchronized segment is no slower than stopping. If no scale ' +
      'qualifies, stop at the waypoint.',
    'Start the next segment from the arrival state, and repeat until the last waypoint.',
  ],
  implementation: [
    'Every piece is closed form, written from scratch so that the Python library and this page ' +
      'run identical code. The ruckig package itself has no browser port.',
    'Each joint searches its cruise velocity over 72 sampled fractions of the velocity limit, ' +
      'then refines it with 60 bisection steps. It also tries cruising at the start or the ' +
      'target velocity, and both directions of motion.',
    'Synchronization only lowers the cruise velocity. Ruckig also lowers the jerk or ' +
      'acceleration of a profile to stretch it, so from a moving state this planner can be ' +
      'slower than Ruckig.',
    'A segment that starts and ends at rest moves along the straight line to the waypoint, ' +
      'like Ruckig’s phase synchronization. Other segments let each joint move on its own.',
    'Waypoint velocities come from a separate TOPP-RA run with 100 grid intervals. ' +
      'The free Ruckig Community Version plans intermediate waypoints only through a cloud ' +
      'API, and the commercial Ruckig Pro does it locally.',
    'Segments are planned greedily, one at a time. A pass-through gives up after 30 ' +
      'lengthenings of $T$, and the whole run never looks past the next waypoint.',
    'Without a jerk limit in the problem, the jerk limit defaults to 10 times the ' +
      'acceleration limit, in units of 1/s.',
  ],
  strengths: [
    'Jerk stays within its limit, so the acceleration is continuous and the robot runs smoothly.',
    'Starts from any position, velocity and acceleration, so it replans while the robot moves.',
    'Fast: each segment is a handful of closed-form profiles, with no optimization solver.',
    'Passes waypoints at speed when the jerk limit allows, so it is far quicker than stopping ' +
      'at each one.',
  ],
  weaknesses: [
    'Leaves the spline between waypoints, so the motion can swing wide of the planned path ' +
      'and of the obstacles the planner avoided.',
    'Greedy: a fast pass through one waypoint can make the next segment slower, and the ' +
      'search never trades one against the other.',
    'Slower than TOPP-RA, about 1.5 times in the main demo, because the acceleration must ramp ' +
      'up and down instead of jumping.',
    'The waypoint velocities ignore jerk, so they are guesses that the planner often has to ' +
      'scale down or drop.',
  ],
  useWhen:
    'You need smooth motion on real hardware and can accept leaving the path slightly between ' +
    'waypoints, for example teleoperation or streaming targets, or as a smoothing stage after a ' +
    'time-optimal parameterization.',
  figureGuide:
    'Jerk-limited takes 7.04 s against 6.50 s for TOPP-RA, only about 8% slower on this path. ' +
    'In the joint-space plot, the first segment starts and ends at rest, so it runs straight to ' +
    'the second waypoint; after that the curve bulges up to about 0.24 rad away from the spline ' +
    'and meets it again only at the waypoints. On this path the planner stops at the second ' +
    'waypoint, because no scaled TOPP-RA velocity there beats stopping, and passes the third at ' +
    'full TOPP-RA velocity. The phase plane shows no jerk-limited curve, since the method plans ' +
    'in time, not along the path. In the charts of joint 1, the acceleration ramps between the ' +
    'dashed limits instead of jumping, and the jerk stays inside its dashed limit, while the ' +
    'TOPP-RA jerk spikes to the edge of the chart.',
  references: [
    {
      citation:
        'L. Berscheid and T. Kröger, "Jerk-limited real-time trajectory generation with ' +
        'arbitrary target states," Robotics: Science and Systems (RSS), 2021.',
      url: 'https://arxiv.org/abs/2105.04830',
    },
    {
      citation: 'Ruckig: the authors’ C++ and Python library, with the Community and Pro versions.',
      url: 'https://github.com/pantor/ruckig',
    },
    {
      citation:
        'T. Kröger and F. M. Wahl, "Online trajectory generation: Basic concepts for ' +
        'instantaneous reactions to unforeseen events," IEEE Transactions on Robotics, ' +
        '26(1):94-111, 2010.',
    },
    {
      citation:
        'H. Pham and Q.-C. Pham, "A new approach to time-optimal path parameterization based on ' +
        'reachability analysis," IEEE Transactions on Robotics, 34(3):645-659, 2018. ' +
        'The source of the waypoint velocities.',
      url: 'https://arxiv.org/abs/1707.07239',
    },
  ],
};
