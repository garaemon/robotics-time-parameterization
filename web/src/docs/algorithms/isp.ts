import type { AlgorithmDoc } from '../types';

export const ISP_DOC: AlgorithmDoc = {
  slug: 'isp',
  shortName: 'ISP',
  overview:
    'ISP times a list of waypoints by fitting, for each joint, a cubic spline in time ' +
    'through them. It then stretches the segment durations until the spline accelerations ' +
    'at the waypoints are within their limits. Because the spline is the motion itself, ' +
    'not an estimate, the acceleration stays within its limit between waypoints too, and ' +
    'it changes continuously.',
  sections: [
    {
      heading: 'A cubic spline in time',
      body:
        '<p>Like IPTP, ISP chooses only the waypoint times $t_0 = 0 < \\dots < t_n$, with ' +
        'segment durations $h_k = t_{k+1} - t_k$. It has no path parameter $s$. For each ' +
        'joint, the motion $q(t)$ is a cubic on every segment, joined so that position, ' +
        'velocity, and acceleration are continuous at the waypoints. With the knot ' +
        'accelerations $a_k$ as unknowns and the slopes $m_k = (q_{k+1} - q_k)/h_k$, ' +
        'continuity of velocity gives one equation per interior waypoint:</p>' +
        '$$h_{k-1} a_{k-1} + 2\\,(h_{k-1} + h_k)\\,a_k + h_k a_{k+1} = 6\\,(m_k - m_{k-1}).$$' +
        '<p>The spline is <em>clamped</em>: the velocity is given at both ends, the start ' +
        'velocity $v_0$ and zero at the goal. Those conditions add one equation at each end:</p>' +
        '$$2h_0 a_0 + h_0 a_1 = 6\\,(m_0 - v_0), \\qquad ' +
        'h_{n-1} a_{n-1} + 2h_{n-1} a_n = 6\\,(v_n - m_{n-1}), \\quad v_n = 0.$$' +
        '<p>The system is tridiagonal, so the Thomas algorithm solves it in $O(n)$ time. ' +
        'The interior knot velocities follow as ' +
        '$v_k = m_k - (2a_k + a_{k+1})\\,h_k/6$.</p>',
    },
    {
      heading: 'Two extra points for zero end acceleration',
      body:
        '<p>The clamped spline fixes the end velocities but leaves the end accelerations to ' +
        'whatever the system yields, usually not zero. To start and stop smoothly, ISP ' +
        'inserts two knots. The first goes 10% of the way along the straight line from $q_0$ ' +
        'to the next waypoint, the second 90% of the way from the second-last waypoint to ' +
        'the goal. These initial positions only set the initial durations of the split ' +
        'segments. Before every fit, each joint moves the two knots again: the first along ' +
        'the line from $q_0$ to its right neighbor, the second along the line from its left ' +
        'neighbor to $q_n$.</p>' +
        '<p>The code fits two trial splines. The <em>low</em> trial puts the first extra knot ' +
        'on $q_0$ and the second on the waypoint before the second extra knot. The ' +
        '<em>high</em> trial puts the first on the waypoint after the first extra knot and ' +
        'the second on $q_n$. Both knots move together between ' +
        'the trials. It then solves $a_0 = 0$ for the first knot and $a_n = 0$ for the ' +
        'second by linear interpolation between the trials, each end on its own. This ' +
        'decoupled solve ignores that $a_0$ also depends a little on the second knot and ' +
        '$a_n$ on the first, so the end accelerations are zero only approximately. With 52 ' +
        "knots the coupling is negligible: on this page's path $|a_0|$ and $|a_n|$ stay " +
        'below $10^{-12}$ rad/s$^2$. The solution may extrapolate past the ends of the line. ' +
        'On this path the first extra knot ends up about 0.4% of the way along it.</p>',
    },
    {
      heading: 'Stretching until the knots fit',
      body:
        '<p>With a start at rest, scaling every duration by $c$ divides the knot ' +
        'velocities by $c$ and the accelerations by $c^2$. So a knot whose acceleration is ' +
        '$r_k = |a_k|/\\ddot q_{\\max}$ times its limit asks for a stretch of $\\sqrt{r_k}$. ' +
        'ISP applies only a damped part of that stretch,</p>' +
        '$$c_k = 1 + \\frac{\\sqrt{\\max(r_k, 1)} - 1}{16}.$$' +
        '<p>In one pass, every joint fits its spline on the current durations. Each segment ' +
        'takes the largest $c_k$ of its two end knots over all joints, and all durations are ' +
        'multiplied by their factors at once. The next pass moves the extra knots and ' +
        'refits, so the factors compound. The loop stops when ' +
        '$\\sqrt{\\max(r_k, 1)} \\le 1.01$ at every knot of every joint, that is ' +
        '$|a_k| \\le 1.0201\\,\\ddot q_{\\max}$. MoveIt has no iteration cap. This page ' +
        'needs 58 passes.</p>' +
        '<p>A final uniform scale $c = \\max(1, \\rho_v, \\sqrt{\\rho_a})$ then fixes the ' +
        'remaining excess. Here $\\rho_v$ is the largest ratio of an interior knot velocity ' +
        'to its limit, and $\\rho_a$ the largest ratio of a knot acceleration to its limit, ' +
        'so the scale never shortens the motion. The spline is refit on the scaled durations ' +
        'with the extra knots left where they were.</p>' +
        '<p>A nonzero start velocity $v_0$ breaks the scaling argument, because the clamped ' +
        '$v_0$ does not shrink when time stretches. The code does not correct for this. The ' +
        'stretch loop still measures each refit, so it still meets its stop rule. The final ' +
        'refit, however, is no longer a pure scaling, and with the extra knots not moved ' +
        "again, $a_0$ is no longer zero. On this page's path, a start at 0.8 rad/s in both " +
        'joints ends with $a_0 \\approx -3.7$ rad/s$^2$, 1.85 times the limit.</p>' +
        '<p>Between knots, the acceleration of a cubic is linear, so its extremes lie at ' +
        'the knots. That is why checking the knots is enough for acceleration, unlike IPTP. ' +
        'The velocity is quadratic, so it can still peak slightly above the limit between ' +
        'knots. The jerk is constant on each segment and jumps at the knots: bounded, but ' +
        'not limited.</p>',
    },
  ],
  steps: [
    'Insert the two extra knots at 10% and 90% of the first and last segments.',
    'Set each segment to the shortest duration the velocity limits allow, ' +
      '$h_k = \\max_j |q_{k+1,j} - q_{k,j}| / \\dot q_{j,\\max}$, plus machine epsilon.',
    'For each joint, place the two extra knots with the two trial fits, then solve the ' +
      'tridiagonal system for the knot accelerations.',
    'If $\\sqrt{\\max(r_k, 1)} \\le 1.01$ at every knot of every joint, go to step 6.',
    'Multiply each $h_k$ by the largest damped factor $c_k$ of its two end knots over all ' +
      'joints, then go back to step 3.',
    'Scale all durations by $\\max(1, \\rho_v, \\sqrt{\\rho_a})$, refit the spline ' +
      'without moving the extra knots, and return the times, positions, velocities, and ' +
      'accelerations of the knots.',
  ],
  implementation: [
    'A port of <em>iterative_spline_parameterization.cpp</em> from the MoveIt 2 Humble ' +
      'branch, with its default of adding the two extra points.',
    'MoveIt receives dense waypoints from a planner. To give ISP the same geometry as the ' +
      'path-based methods, the demo first samples 50 points at evenly spaced values of the ' +
      'path parameter $s$ in $[0, L]$, both ends included, on the spline described in the ' +
      'shared setup on the overview page. With the two extra knots, ISP times 52 points.',
    'MoveIt and the Python port loop until convergence. The browser port stops with an ' +
      'error after 100,000 passes, so a stuck input cannot freeze the page.',
    'The extra points move independently in each joint, so near the ends the motion can ' +
      'leave the sampled path slightly.',
    "The spline starts with the robot's current velocity, so a replan keeps the speed. " +
      'The target start acceleration is always zero, even when the robot was accelerating.',
    'The demo interpolates the knots with quintics that match position, velocity, and ' +
      'acceleration at both ends of each segment. The cubic of the spline already matches ' +
      'those six values, so the quintic reproduces the spline exactly.',
  ],
  strengths: [
    'From rest, the acceleration is continuous and within its limit everywhere, not only at ' +
      'the waypoints.',
    'From rest, it starts and ends with zero acceleration, so the robot starts and stops ' +
      'gently.',
    'Continues from a nonzero start velocity.',
    'Fast: each refit is a tridiagonal solve, linear in the number of waypoints.',
  ],
  weaknesses: [
    'Not time-optimal. The local stretching and the final uniform scale leave time on the ' +
      "table, about 10% on the comparison page's 6-axis arm.",
    'The jerk is not limited. It is constant on each segment and jumps at the knots.',
    'Velocity is checked only at the knots and can peak slightly above the limit between them.',
    'The rating box reports that ISP stays within its limits. That holds on the comparison ' +
      "page's 6-axis arm, from rest and when replanning while moving, within 0.4%. The " +
      'exceptions on this page are the velocity between knots and a moving start on the ' +
      'two-joint path, where the start acceleration can exceed its limit.',
    'From a moving start, the final scale leaves a nonzero start acceleration that can ' +
      'exceed the limit, as the section above shows.',
    'In MoveIt, a test in moveit2#1780 found that ISP returned a wrong final state for a ' +
      'nonzero boundary velocity without reporting an error.',
  ],
  useWhen:
    'You have a dense list of waypoints, want continuous acceleration with no path fitting, ' +
    'and can give up some speed. It also suits replanning, where the robot must continue at ' +
    'its current speed, if the jerk needs no hard limit and a short acceleration overshoot ' +
    'at the start is acceptable.',
  figureGuide:
    'The joint-space curve of ISP lies on top of TOPP-RA, because ISP times points sampled ' +
    'from the same spline. ISP plans no path speed, so it does not appear in the phase plane, ' +
    'only TOPP-RA does. In the acceleration chart, the ISP curve is a chain of straight ' +
    'pieces that starts and ends at zero and stays inside the dashed limits, while TOPP-RA ' +
    'jumps between them. The jerk chart shows the steps of a piecewise constant jerk, about ' +
    'twice the dashed limit at its peak for joint 1, but far below the spikes of TOPP-RA. ' +
    'The total time is about 6.66 s, about 2.5% longer than the 6.50 s of TOPP-RA on this ' +
    'gentle path.',
  references: [
    {
      citation:
        'K. Anderson, MoveIt 2 (Humble), iterative_spline_parameterization.cpp, 2017, the ' +
        'source this demo ports.',
      url: 'https://github.com/moveit/moveit2/blob/humble/moveit_core/trajectory_processing/src/iterative_spline_parameterization.cpp',
    },
    {
      citation:
        'moveit2#1780: the pull request that removed IPTP and ISP from MoveIt 2 in favor of ' +
        'TOTG, merged in December 2022.',
      url: 'https://github.com/moveit/moveit2/pull/1780',
    },
  ],
};
