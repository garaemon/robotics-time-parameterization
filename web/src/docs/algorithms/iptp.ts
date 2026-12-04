import type { AlgorithmDoc } from '../types';

export const IPTP_DOC: AlgorithmDoc = {
  slug: 'iptp',
  shortName: 'IPTP',
  overview:
    'IPTP times a list of waypoints directly, without a continuous path. It starts every ' +
    'segment at the shortest duration the velocity limits allow, then keeps lengthening ' +
    'segments until the acceleration estimated at each waypoint is within its limit. ' +
    'It is simple and fast, but it checks limits only at the waypoints, so the motion ' +
    'between them can break the acceleration limit badly.',
  sections: [
    {
      heading: 'Timing waypoints instead of a path',
      body:
        '<p>The path-based methods, such as TOPP-RA, fit a curve $q(s)$ and choose a speed ' +
        '$\\dot s$ along it. IPTP has no curve. It receives waypoints $q_0, \\dots, q_n$ ' +
        'and chooses only their times $t_0 = 0 < t_1 < \\dots < t_n$, or equivalently the ' +
        'segment durations $h_k = t_{k+1} - t_k$. Every quantity it checks comes from finite ' +
        'differences. The velocity of segment $k$ is</p>' +
        '$$v_{k+1/2} = \\frac{q_{k+1} - q_k}{h_k},$$' +
        '<p>and the velocity it reports at waypoint $k$ is the mean ' +
        '$\\tfrac12 (v_{k-1/2} + v_{k+1/2})$. The first and last waypoints have only one ' +
        'neighbor, so IPTP mirrors it: the start acts as if $q_{-1} = q_1$ with ' +
        '$h_{-1} = h_0$, and the goal as if $q_{n+1} = q_{n-1}$ with $h_n = h_{n-1}$. The ' +
        'two segment velocities at an end then cancel, so the robot starts and ends at ' +
        'rest.</p>',
    },
    {
      heading: 'The parabola at each waypoint',
      body:
        '<p>Three consecutive waypoints with their times define a parabola in time. ' +
        'Its second derivative is the acceleration IPTP assigns to the middle waypoint:</p>' +
        '$$a_k = \\frac{2\\,(v_{k+1/2} - v_{k-1/2})}{h_{k-1} + h_k}.$$' +
        '<p>With the mirrored ends, the formula gives $a_0 = 2\\,(q_1 - q_0)/h_0^2$ and ' +
        '$a_n = 2\\,(q_{n-1} - q_n)/h_{n-1}^2$. The name comes from this parabola. Lengthening one segment lowers only its own ' +
        'velocity, so $|a_k|$ does not always shrink at first. For example, with ' +
        '$v_{k-1/2} = 1$, $h_{k-1} = 1$, and $q_{k+1} - q_k = 0.5$, raising $h_k$ from 1 to ' +
        '1.5 moves $a_k$ from $-0.5$ to $-0.533$. The denominator grows without bound, ' +
        'though, so $a_k \\to 0$ as either duration grows, and the search for a long enough ' +
        'segment always ends.</p>' +
        '<p>By design, IPTP only ever <em>stretches</em> time. It never shortens a segment, ' +
        'so the segment velocities, which start at the velocity limit or below it, stay ' +
        'within the limit.</p>',
    },
    {
      heading: 'Why the limits break between waypoints',
      body:
        '<p>IPTP returns positions, velocities, and accelerations at the waypoints only. ' +
        'A controller has to fill the gaps, typically with the quintic polynomial that ' +
        'matches all six boundary values of a segment. The two ends of a segment come from ' +
        '<em>different</em> parabolas, with different accelerations. The quintic has to ' +
        'bend from one to the other within a short segment, and its acceleration swings ' +
        'well past both ends. Nothing in IPTP looks at these swings, so the interpolated ' +
        'acceleration can be several times the limit even though every $a_k$ fits. The ' +
        'velocity can also overshoot a little for the same reason.</p>' +
        '<p>The stretching is also greedy and local. It lengthens whichever segment the ' +
        'current sweep reaches, by at most a fixed amount per update. The result is ' +
        'neither time-optimal nor a minimum of any stated cost.</p>',
    },
  ],
  steps: [
    'For each segment, set $h_k = \\max_j |q_{k+1,j} - q_{k,j}| / \\dot q_{j,\\max}$, the ' +
      'shortest duration that keeps every joint within its velocity limit.',
    'For each joint, sweep forward over $k = 0, \\dots, n - 1$. Where ' +
      '$|a_k| > \\ddot q_{j,\\max} + 0.01$, lengthen $h_k$, the segment after the waypoint: ' +
      'multiply a copy of $h_k$ by 1.01, holding every other duration fixed, until ' +
      '$|a_k| \\le \\ddot q_{j,\\max}$. Set $h_k$ to that value or to $h_k + 0.01$ s, ' +
      'whichever is smaller. At $k = 0$ the mirrored copy keeps the old $h_0$ during the search.',
    'Sweep the same joint backward over $k = n, \\dots, 1$, lengthening $h_{k-1}$, the ' +
      'segment before the waypoint, in the same way. At $k = n$ the mirrored copy ' +
      'likewise keeps the old $h_{n-1}$ during the search. Both sweeps change the durations in ' +
      'place, so later waypoints see the new values. The start is thus checked only forward, ' +
      'the goal only backward.',
    'One iteration runs both sweeps for every joint in turn. Stop after an iteration that ' +
      'changes nothing, or after 100 iterations.',
    'Set $t_k$ from the durations, and give each waypoint the mean velocity and the parabola ' +
      'acceleration, with the mirrored ends. The start velocity is zero, but $a_0$ is not, so ' +
      'the acceleration jumps at $t = 0$.',
  ],
  implementation: [
    'A line-by-line port of <em>iterative_time_parameterization.cpp</em> from the MoveIt 2 ' +
      'Humble branch, with its defaults: 100 iterations, at most 0.01 s added per update, ' +
      'and a tolerance of 0.01 rad/s$^2$ above the acceleration limit.',
    'MoveIt receives dense waypoints from a planner. To give IPTP the same geometry as the ' +
      'path-based methods, the demo first samples 50 points at evenly spaced values of the ' +
      'path parameter $s$ in $[0, L]$, both ends included, on the spline described in the ' +
      'shared setup on the overview page. IPTP times those points.',
    'The demo interpolates the timed waypoints with quintic polynomials that match position, ' +
      'velocity, and acceleration at both ends of each segment, as a ROS joint trajectory ' +
      'controller does when it receives all three. The limit violations in the charts come ' +
      'from this interpolation.',
    'Like MoveIt, it ignores the start velocity and always starts from rest, so a replan ' +
      'while the robot moves makes the speed jump to zero.',
  ],
  strengths: [
    'Very simple: a few finite differences and a stretching loop, with no solver and no ' +
      'path fitting.',
    'Fast: each sweep is linear in the number of waypoints and joints.',
    'Works directly on the waypoint list a planner returns.',
    'Always returns a timing. There is no infeasible case to report.',
  ],
  weaknesses: [
    'Checks limits only at the waypoints. Between them, the quintic interpolation exceeds ' +
      "the acceleration limit by 2.5 to 4 times on the comparison page's 6-axis arm, and " +
      'the velocity limit slightly.',
    'Not time-optimal. Its speed comes from where it checks limits, not from a better ' +
      "timing: it ignores the motion between waypoints. On this page's path it is even " +
      'slower than TOPP-RA while still breaking the acceleration limit.',
    'Always starts and ends at rest, so it cannot continue a moving robot.',
    'The result depends on the waypoint spacing and on the sweep order.',
    'No jerk limit. The acceleration jumps at the start and swings between waypoints.',
  ],
  useWhen:
    'Mostly as a historical baseline: IPTP was the time parameterization of early MoveIt ' +
    'releases and still ships in MoveIt 1 and MoveIt 2 Humble. Prefer TOTG or TOPP-RA for new ' +
    'work, unless the robot tolerates short acceleration overshoots and the code must stay ' +
    'minimal.',
  figureGuide:
    'The joint-space curve of IPTP lies on top of TOPP-RA, because IPTP times 50 points ' +
    'sampled from the same spline. IPTP plans no path speed, so it does not appear in the ' +
    'phase plane, only TOPP-RA does. In the acceleration chart, the IPTP curve swings ' +
    'between the waypoints and crosses the dashed limits. On Joint 1 the largest spike is ' +
    'about 2.7 rad/s$^2$ against a limit of 2, shortly before the end. Switch to Joint 2 to ' +
    'see the worst case: about 6.2 rad/s$^2$, roughly 3 times the limit, just after the ' +
    'start and again just before the end, with a velocity peak about 1.13 times its limit. The total time is ' +
    'about 6.60 s, slightly longer than the 6.50 s of TOPP-RA.',
  references: [
    {
      citation:
        'MoveIt 2 (Humble), iterative_time_parameterization.cpp, the source this demo ports.',
      url: 'https://github.com/moveit/moveit2/blob/humble/moveit_core/trajectory_processing/src/iterative_time_parameterization.cpp',
    },
    {
      citation:
        'moveit2#1780: the pull request that removed IPTP and ISP from MoveIt 2 in favor of ' +
        'TOTG, merged in December 2022.',
      url: 'https://github.com/moveit/moveit2/pull/1780',
    },
  ],
};
