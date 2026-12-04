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
        'Ruckig library, fast enough to run in every control cycle. This demo plans the ' +
        'same kind of motion with its own, simpler planner, described below.</p>',
    },
    {
      heading: 'One joint: changing velocity',
      body:
        '<p>A joint has position $p$, velocity $v$ and acceleration $a$, with limits ' +
        '$V$, $A$ and $J$ on their magnitudes. It moves in phases of constant jerk ' +
        '$j \\in \\{+J, 0, -J\\}$. A phase of length $h$ updates the state exactly:</p>' +
        '$$p \\mathrel{+}= v h + \\tfrac12 a h^2 + \\tfrac16 j h^3, \\quad ' +
        'v \\mathrel{+}= a h + \\tfrac12 j h^2, \\quad a \\mathrel{+}= j h.$$' +
        '<p>The building block brings $(v_0, a_0)$ to $(v_1, 0)$ as fast as possible. ' +
        'The phase lengths are computed from $a_0$ clipped to $[-A, A]$; the clipping ' +
        'does not change the start state, which the phases are then applied to as it is. ' +
        'Ramping $a_0$ straight to zero would end at the settled velocity ' +
        '$v_s = v_0 + a_0|a_0| / (2J)$. If $v_1 = v_s$, that single ramp of length ' +
        '$|a_0|/J$ is the answer. Otherwise the sign $d = \\operatorname{sign}(v_1 - v_s)$ ' +
        'says which way the acceleration must go, and with the mirrored ' +
        '$\\tilde a = d\\,a_0$ and the gain $g = d\\,(v_1 - v_0)$ the peak acceleration is</p>' +
        '$$a_p = \\sqrt{J g + \\tilde a^2 / 2}.$$' +
        '<p>The change is three phases: jerk $dJ$ for $(a_p - \\tilde a)/J$, jerk $0$ for ' +
        'a hold $w$, and jerk $-dJ$ for $a_p/J$. When $a_p \\le A$, the hold is zero. ' +
        'Otherwise $a_p$ is clipped to $A$ and the hold makes up the missing gain:</p>' +
        '$$w = \\frac{g - (2A^2 - \\tilde a^2)/(2J)}{A}.$$' +
        '<p>The mirroring covers decreases and negative $a_0$ with the same formula. It ' +
        'also covers overshoot: when $a_0$ is so large that even ramping it to zero passes ' +
        '$v_1$, $v_s$ lies beyond $v_1$, $d$ flips, and the acceleration ramps through ' +
        'zero to a peak of the opposite sign. In every case $a_p > \\tilde a$, so no ' +
        'phase has a negative length.</p>',
    },
    {
      heading: 'One joint: the fastest move to a target',
      body:
        '<p>A move to position $p_f$, arriving with velocity $v_f$ and zero acceleration, ' +
        'is built for a chosen nonzero cruise velocity $v_p$. It changes velocity from ' +
        '$(v_0, a_0)$ to $v_p$, cruises, and changes from $v_p$ to $v_f$: up to seven ' +
        'phases, the classic S-curve. A $v_p$ of the opposite sign to $v_0$ makes the ' +
        'first change pass through zero velocity, which is how a joint backs up. Let ' +
        '$R$ be the distance the two changes leave over. Then:</p>' +
        '<ul>' +
        '<li>The move is <em>valid</em> when $R$ has the sign of $v_p$, with a rounding ' +
        'slack of $10^{-12}(1 + |R|)$.</li>' +
        '<li>The cruise lasts $\\max(R / v_p, 0)$, so a slightly negative $R$ inside the ' +
        'slack becomes no cruise at all.</li>' +
        '<li>The duration is the sum of the phase lengths.</li>' +
        '</ul>' +
        '<p>A higher cruise is usually faster, but not always: when $v_0$ or $v_f$ is ' +
        'itself fast, ramping to a different peak and back can cost more than cruising at ' +
        'that velocity. The search, for the positive and then the negative direction:</p>' +
        '<ol>' +
        '<li>Try $v_p = \\pm f V$ for 72 fractions $f$: the eight values ' +
        '$10^{-9}, 10^{-8}, \\dots, 10^{-2}$ and $k/64$ for $k = 1, \\dots, 64$.</li>' +
        '<li>Take the highest valid $f$. If it is below $1$, bisect 60 times between it ' +
        'and the next, invalid, sample, and keep the highest valid $v_p$.</li>' +
        '<li>Collect the candidates in this order: a cruise at $v_0$, a cruise at $v_f$, ' +
        'and the move from step 2. A cruise at $v_0$ or $v_f$ counts only when that ' +
        'velocity points in this direction, does not exceed $V$, and gives a valid ' +
        'move.</li>' +
        '<li>Keep the shortest candidate, the earliest in that order on a tie.</li>' +
        '</ol>' +
        '<p>The shorter of the two directions wins, the positive one on a tie. A joint ' +
        'already resting on a target it must reach at rest does not move. If neither ' +
        'direction has a valid move, planning fails.</p>',
    },
    {
      heading: 'Many joints: synchronization',
      body:
        '<p>When every joint starts and ends a segment at rest, the segment runs along ' +
        'the straight line to the waypoint. With the distances $D_j$ of the moving ' +
        'joints, the planner solves one move of a scalar $\\lambda$ from $0$ to $1$ under ' +
        'the limits $\\min_j V_j/|D_j|$, $\\min_j A_j/|D_j|$ and $\\min_j J_j/|D_j|$, ' +
        'then gives joint $j$ the same phases with the jerk scaled by $D_j$. Every joint ' +
        'is a scaled copy of one profile, so the joints finish together on the line, ' +
        'like Ruckig’s phase synchronization.</p>' +
        '<p>Otherwise each joint moves on its own, and every joint, the slowest one ' +
        'included, is fitted to a common time $T$:</p>' +
        '<ol>' +
        '<li>Per direction with a valid move, keep the sampled moves whose $|v_p|$ is ' +
        'below the fastest cruise, plus the fastest move itself.</li>' +
        '<li>Start with $T$ equal to the slowest joint’s fastest duration.</li>' +
        '<li>For each joint, try the positive direction, then the negative one. If $T$ ' +
        'matches the fastest duration up to a relative $10^{-12}$, use that move. ' +
        'Otherwise walk down the samples from the fastest and take the first adjacent ' +
        'pair, both valid, whose durations bracket $T$.</li>' +
        '<li>A joint that rests on its target holds for $T$. A joint with no bracket in ' +
        'either direction makes the attempt fail: grow $T$ by 1% and go back to step 3 ' +
        'for every joint, up to 200 times.</li>' +
        '<li>Once every joint has a bracket, bisect its $|v_p|$ 60 times, keep the end ' +
        'whose duration is at most $T$, and append a zero-jerk span after the last phase ' +
        'to reach $T$ exactly. That span lasts about the bisection resolution, so it ' +
        'moves the joint by a negligible amount.</li>' +
        '</ol>' +
        '<p>A $v_p$ is never zero, but the tiny fractions let a joint creep for as long ' +
        'as it must. Ruckig also lowers the jerk or acceleration of a profile to stretch ' +
        'it, so from a moving state this planner can be slower than Ruckig.</p>',
    },
    {
      heading: 'Passing through waypoints',
      body:
        '<p>Stopping at every waypoint is simple but slow. Passing through needs a ' +
        'velocity for each waypoint, which plain online generation does not provide. ' +
        'This demo takes it from TOPP-RA, run on the spline through the waypoints with ' +
        '100 grid intervals whatever the page setting. At the knot $s_k$ of the spline, ' +
        "the TOPP-RA motion has the joint velocity $v_k = q'(s_k)\\sqrt{x(s_k)}$. The " +
        'knots are grid points, so $x(s_k)$ is read straight from the profile; the code ' +
        'interpolates linearly, which is exact there. The last waypoint gets zero.</p>' +
        '<p>Each segment first plans the fallback: stop at the waypoint, synchronized as ' +
        'above with up to 200 lengthenings. It then tries the end velocities ' +
        '$\\kappa\\,v_k$ for $\\kappa = 1, 0.7, 0.5, 0.3, 0.15$ in turn, with zero end ' +
        'acceleration. An attempt fails when the joints do not synchronize within 30 ' +
        'lengthenings of $T$, or when $T$ would exceed the duration of the stop. A failed ' +
        'attempt moves on to the next $\\kappa$, and when all five fail, the segment ' +
        'stops. The TOPP-RA velocities ignore jerk, so some of them force a joint to ' +
        'overshoot and come back; the cap on $T$ rejects those. Between waypoints each ' +
        'joint follows its own profile, so the joint-space curve leaves the spline and ' +
        'meets it again only at the waypoints.</p>',
    },
  ],
  steps: [
    'Run TOPP-RA with 100 intervals along the spline through the waypoints, and set the ' +
      "target velocity of each inner waypoint to $v_k = q'(s_k)\\sqrt{x(s_k)}$. The last " +
      'waypoint gets zero.',
    'From the current state of every joint, plan the segment that stops at the next waypoint: ' +
      'along the straight line when every joint is at rest, else synchronized to the slowest ' +
      'joint. Its duration $T_{\\text{stop}}$ is the fallback.',
    'For each scale $\\kappa$ in $1, 0.7, 0.5, 0.3, 0.15$, plan every joint’s fastest move ' +
      'to the waypoint with velocity $\\kappa\\,v_k$ and zero acceleration.',
    'Set $T$ to the slowest joint’s fastest time, and fit every other joint to exactly $T$ ' +
      'by bisecting its cruise velocity. When some joint cannot hit $T$, lengthen $T$ by 1%, ' +
      'at most 30 times and never beyond $T_{\\text{stop}}$.',
    'Accept the first scale that synchronizes. If none does, stop at the waypoint.',
    'Start the next segment from the exact arrival state: the waypoint, the chosen velocity, ' +
      'and zero acceleration. Repeat until the last waypoint.',
  ],
  implementation: [
    'Every piece is closed form, written from scratch so that the Python library and this page ' +
      'run identical code. The ruckig package itself has no browser port.',
    'Synchronization only lowers the cruise velocity; it never lowers jerk or acceleration ' +
      'as Ruckig does.',
    'If even the stop fallback cannot be synchronized within 200 lengthenings of $T$, the ' +
      'whole run fails with an error.',
    'The free Ruckig Community Version plans intermediate waypoints only through a cloud API, ' +
      'and the commercial Ruckig Pro does it locally. The TOPP-RA waypoint velocities stand in ' +
      'for that feature.',
    'Segments are planned greedily, one at a time. The run never looks past the next ' +
      'waypoint.',
    'The result has no path and no phase profile, because the joints do not follow a path.',
    'A problem without a jerk limit gets 10 times the acceleration limit, in units of 1/s. ' +
      'The figures on this page set the jerk limit to 10 explicitly.',
  ],
  strengths: [
    'Jerk stays within its limit, so the acceleration is continuous and the robot runs smoothly.',
    'Starts from any position, velocity and acceleration, so it replans while the robot moves.',
    'Fast: each segment is a handful of closed-form profiles, with no optimization solver.',
    'Passes waypoints at speed when the jerk limit allows, instead of stopping at each one.',
  ],
  weaknesses: [
    'Leaves the spline between waypoints, so the motion can swing wide of the planned path ' +
      'and of the obstacles the planner avoided.',
    'Greedy: a fast pass through one waypoint can make the next segment slower, and the ' +
      'search never trades one against the other.',
    'Slower than TOPP-RA, about 1.5 times on the comparison page’s 6-axis arm, because the ' +
      'acceleration must ramp up and down instead of jumping.',
    'The waypoint velocities ignore jerk, so they are guesses that the planner often has to ' +
      'scale down or drop.',
  ],
  useWhen:
    'You need smooth motion on real hardware and can accept leaving the path slightly between ' +
    'waypoints, for example teleoperation or streaming targets, or as a smoothing stage after a ' +
    'time-optimal parameterization.',
  figureGuide:
    'Jerk-limited takes 7.04 s against 6.50 s for TOPP-RA, only about 8% slower on this ' +
    'two-joint path; the 1.5 times of the ratings comes from the 6-axis arm. In the joint-space ' +
    'plot, the first segment starts and ends at rest, so it runs straight to the second ' +
    'waypoint; after that the curve bulges up to about 0.24 rad away from the spline and meets ' +
    'it again only at the waypoints. On this path the planner stops at the second waypoint, ' +
    'because no scaled TOPP-RA velocity there beats stopping, and passes the third at full ' +
    'TOPP-RA velocity. The greedy choice costs time: stopping at both inner waypoints would ' +
    'take 7.00 s. The phase plane shows no jerk-limited curve, since the method plans in time, ' +
    'not along the path. In the charts of joint 1, the acceleration ramps between the dashed ' +
    'limits instead of jumping, and the jerk stays inside its dashed limit, while the TOPP-RA ' +
    'jerk spikes to the edge of the chart.',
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
