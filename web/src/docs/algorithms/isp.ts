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
        'velocity $v_0$ and zero at the goal. Those conditions add one equation at each end, ' +
        'such as $2h_0 a_0 + h_0 a_1 = 6\\,(m_0 - v_0)$. The system is tridiagonal, so ' +
        'the Thomas algorithm solves it in $O(n)$ time.</p>',
    },
    {
      heading: 'Two extra points for zero end acceleration',
      body:
        '<p>The clamped spline fixes the end velocities but leaves the end accelerations to ' +
        'whatever the system yields, usually not zero. To start and stop smoothly, ISP ' +
        'inserts a waypoint 10% of the way into the first segment and another 10% before ' +
        'the end of the last one. It then treats their positions as free. The end ' +
        'acceleration is an affine function of each free position, so two trial fits find ' +
        'the positions that make $a_0 = a_n = 0$. The points are moved again after every ' +
        'change of the durations.</p>',
    },
    {
      heading: 'Stretching until the knots fit',
      body:
        '<p>Scaling every duration by $c$ divides the velocities by $c$ and the ' +
        'accelerations by $c^2$. So a knot whose acceleration is $r$ times its limit asks ' +
        'for a stretch of $\\sqrt{r}$. ISP applies only a damped part of that stretch,</p>' +
        '$$c_k = 1 + \\frac{\\sqrt{r_k} - 1}{16},$$' +
        '<p>to both segments next to the knot, refits the spline, and repeats until every ' +
        '$\\sqrt{r_k}$ is at most 1.01. Stretching locally keeps easy parts of the motion ' +
        'fast. A final uniform scale then brings the largest knot velocity and acceleration ' +
        'exactly within their limits.</p>' +
        '<p>Between knots, the acceleration of a cubic is linear, so its extremes lie at ' +
        'the knots. That is why checking the knots is enough for acceleration, unlike IPTP. ' +
        'The velocity is quadratic, so it can still peak slightly above the limit between ' +
        'knots. The jerk is constant on each segment and jumps at the knots: bounded, but ' +
        'not limited.</p>',
    },
  ],
  steps: [
    'Insert the two extra points next to the ends of the waypoint list.',
    'Start each segment at the shortest duration the velocity limits allow.',
    'For each joint, move the two extra points so that the end accelerations are zero, and ' +
      'solve the tridiagonal system for the knot accelerations.',
    'If every knot acceleration is within about 2% of its limit, stop. Otherwise stretch the ' +
      'two segments next to each offending knot by the damped factor and go back to step 3.',
    'Scale all durations by one factor so that the largest interior knot velocity and the ' +
      'largest knot acceleration are within their limits.',
    'Fit the spline once more and return the times, positions, velocities, and ' +
      'accelerations of the knots.',
  ],
  implementation: [
    'A port of <em>iterative_spline_parameterization.cpp</em> from the MoveIt 2 Humble ' +
      'branch, with its default of adding the two extra points.',
    'MoveIt receives dense waypoints from a planner. To give ISP the same geometry as the ' +
      'path-based methods, the demo first samples 50 points evenly spaced along the cubic ' +
      'spline path that TOPP-RA uses, so ISP times 52 points in all.',
    'The extra points move independently in each joint, so near the ends the motion can ' +
      'leave the sampled path slightly.',
    "The spline starts with the robot's current velocity, so a replan keeps the speed. " +
      'The start acceleration is always set to zero, even when the robot was accelerating.',
    'The demo interpolates the knots with quintics that match position, velocity, and ' +
      'acceleration at both ends of each segment. The cubic of the spline already matches ' +
      'those six values, so the quintic reproduces the spline exactly.',
  ],
  strengths: [
    'Acceleration is continuous and within its limit everywhere, not only at the waypoints.',
    'Starts and ends with zero acceleration, so the robot starts and stops gently.',
    'Continues from a nonzero start velocity.',
    'Fast: each refit is a tridiagonal solve, linear in the number of waypoints.',
  ],
  weaknesses: [
    'Not time-optimal. The local stretching and the final uniform scale leave time on the ' +
      'table, about 10% in the demo scenarios.',
    'The jerk is not limited. It is constant on each segment and jumps at the knots.',
    'Velocity is checked only at the knots and can peak slightly above the limit between them.',
    'In MoveIt, a test in moveit2#1780 found that ISP returned a wrong final state for a ' +
      'nonzero boundary velocity without reporting an error.',
  ],
  useWhen:
    'You have a dense list of waypoints, want continuous acceleration with no path fitting, ' +
    'and can give up some speed. It is a reasonable choice for streaming or replanning, where ' +
    'the robot must continue at its current speed, if the jerk does not need a hard limit.',
  figureGuide:
    'The joint-space curve of ISP lies on top of TOPP-RA, because ISP times points sampled ' +
    'from the same spline. ISP plans no path speed, so it does not appear in the phase plane, ' +
    'only TOPP-RA does. In the acceleration chart, the ISP curve is a chain of straight ' +
    'pieces that starts and ends at zero and stays inside the dashed limits, while TOPP-RA ' +
    'jumps between them. The jerk chart shows the steps of a piecewise constant jerk, about ' +
    'twice the dashed limit at its peak for joint 1, but far below the spikes of TOPP-RA. ' +
    'The total time is about 6.66 s, only 2% longer than the 6.50 s of TOPP-RA on this ' +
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
