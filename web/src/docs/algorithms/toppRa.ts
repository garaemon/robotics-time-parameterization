import type { AlgorithmDoc } from '../types';

export const TOPP_RA_DOC: AlgorithmDoc = {
  slug: 'topp-ra',
  shortName: 'TOPP-RA',
  overview:
    'TOPP-RA finds the fastest timing along a fixed path. It treats the path as a chain of ' +
    'small stages and asks, stage by stage, which path speeds can still reach the goal. ' +
    'Each question is a linear program with only two variables, so the whole method is fast ' +
    'and, unlike the classical integration methods, never has to hunt for switch points.',
  sections: [
    {
      heading: 'From joint limits to a problem in two variables',
      body:
        '<p>The path $q(s)$ is fixed, with $s$ running from $0$ to the path length $L$. ' +
        'Only the timing $s(t)$ is free. The chain rule turns joint velocity and ' +
        'acceleration into path quantities:</p>' +
        "$$\\dot q = q'(s)\\,\\dot s, \\qquad \\ddot q = q'(s)\\,\\ddot s + q''(s)\\,\\dot s^2.$$" +
        '<p>With the squared path speed $x = \\dot s^2$ and the path acceleration ' +
        '$u = \\ddot s$, every limit becomes linear in $(u, x)$:</p>' +
        "$$|q_j'(s)|\\sqrt{x} \\le \\dot q_{j,\\max}, \\qquad " +
        "|q_j'(s)\\,u + q_j''(s)\\,x| \\le \\ddot q_{j,\\max}.$$" +
        '<p>The two variables are tied by $dx/ds = 2u$. That is the whole problem: ' +
        'reach $s = L$ in the least time $T = \\int_0^L ds/\\sqrt{x}$, which means keeping ' +
        '$x$ as large as the constraints allow.</p>',
    },
    {
      heading: 'Stages and controllable sets',
      body:
        '<p>A grid $0 = s_0 < s_1 < \\dots < s_N = L$ splits the path into stages of length ' +
        '$\\Delta_i = s_{i+1} - s_i$. Holding $u_i$ constant over a stage gives an exact ' +
        'update of the state:</p>' +
        '$$x_{i+1} = x_i + 2\\Delta_i u_i.$$' +
        '<p>The <em>controllable set</em> $K_i$ is the interval of $x_i$ from which some ' +
        'choice of $u_i, u_{i+1}, \\dots$ reaches the goal without breaking a limit. ' +
        'At the goal, $K_N = \\{0\\}$ because the robot stops. One stage back, $K_i$ holds ' +
        'every $x_i$ for which some admissible $u_i$ lands $x_{i+1}$ inside $K_{i+1}$. ' +
        'The constraints of stage $i$ and the target interval are all half-planes in ' +
        '$(u_i, x_i)$, so the lowest and highest such $x_i$ come from two small linear ' +
        'programs.</p>',
    },
    {
      heading: 'Why the greedy forward pass is fast and (nearly) optimal',
      body:
        '<p>Once every $K_i$ is known, the forward pass never needs to look ahead: any ' +
        '$x_{i+1}$ inside $K_{i+1}$ is guaranteed to have a way out. So at each stage it ' +
        'takes the largest $u_i$ that keeps $x_{i+1}$ inside $K_{i+1}$. Larger $x$ means ' +
        'shorter time, and Pham and Pham prove that this greedy choice is optimal for a ' +
        'small enough grid when the path has no zero-inertia points, where some ' +
        "$q_j'(s)$ crosses zero. Where such points exist, the extra time is at most " +
        '$O(\\Delta)$. The resulting profile is the same bang-bang curve that numerical ' +
        'integration finds: full acceleration, then full braking, touching the maximum ' +
        'velocity curve where a limit is active.</p>',
    },
  ],
  steps: [
    'Fit the path through the waypoints and place a grid of $N + 1$ points along it.',
    'At each grid point, write every velocity and acceleration limit as a half-plane in $(u, x)$.',
    'Set $K_N = \\{0\\}$. For $i = N - 1$ down to $0$, solve two linear programs for the ' +
      'lowest and highest $x_i$ that can step into $K_{i+1}$. Stop with an error if $K_i$ is empty.',
    'Clip the start speed into $K_0$. A robot that already moves too fast to stop in time ' +
      'is slowed to the fastest controllable speed.',
    'For $i = 0$ to $N - 1$, pick the largest admissible $u_i$ with ' +
      '$x_i + 2\\Delta_i u_i \\in K_{i+1}$ and step forward.',
    'Convert the speeds into times with $t_{i+1} - t_i = 2\\Delta_i / (\\sqrt{x_i} + \\sqrt{x_{i+1}})$.',
  ],
  implementation: [
    'The path is a cubic spline through the waypoints, parameterized by chord length, the ' +
      'same path that Convex, NI, and the fixed-shape baselines use.',
    'Each stage enforces the limits at both of its ends, with $u_i$ held constant between ' +
      'them. The original library calls this the interpolation scheme. It keeps the ' +
      'acceleration within its limit along the whole stage, not only at the grid points.',
    'Each two-variable linear program is solved exactly by clipping a feasible interval ' +
      'against each constraint line, instead of calling a general LP solver.',
    'Only kinematic limits are modeled. The original also handles torque limits, ' +
      'which are linear in $(u, x)$ in the same way.',
    'A short path piece, such as a tight blend, always gets at least eight grid intervals.',
  ],
  strengths: [
    'Time-optimal up to the grid resolution, with a guarantee instead of a heuristic.',
    'Robust: no switch points to search for and no special cases at dynamic singularities.',
    'Fast: $O(mN)$ for $m$ constraints and $N$ stages, about a millisecond here.',
    'Starts from any path speed, so it replans smoothly while the robot moves.',
    'The controllable sets tell a planner which speeds are safe at every point, for free.',
  ],
  weaknesses: [
    'Bang-bang: the acceleration jumps between its extremes, so jerk is unbounded and the ' +
      'robot shakes. Real controllers smooth the result or add a jerk-limited stage.',
    'Follows the given path exactly, so a path with sharp turns forces slow speeds there.',
    'The result is only as fine as the grid; a coarse grid is slightly slower than optimal.',
  ],
  useWhen:
    'You have a smooth geometric path from a planner and want the fastest motion that respects ' +
    'joint velocity, acceleration, or torque limits, for example as the time parameterization ' +
    'stage after a sampling-based planner.',
  figureGuide:
    'This page compares TOPP-RA with itself, so only one curve appears. In the phase plane, ' +
    'the solid curve touches the dashed maximum velocity curve at its dips, where some joint ' +
    'reaches a limit; between those points it climbs and falls as steeply as the limits allow. ' +
    'In the charts, joint 1 comes close to its velocity limit, and its acceleration changes in ' +
    'steps instead of ramps, which shows up as tall spikes in the jerk chart.',
  references: [
    {
      citation:
        'H. Pham and Q.-C. Pham, "A new approach to time-optimal path parameterization based on ' +
        'reachability analysis," IEEE Transactions on Robotics, 34(3):645-659, 2018.',
      url: 'https://arxiv.org/abs/1707.07239',
    },
    {
      citation: 'toppra: the authors’ Python and C++ library.',
      url: 'https://github.com/hungpham2511/toppra',
    },
  ],
};
