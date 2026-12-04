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
        '<p>The path $q(s)$ is fixed, with $s$ running from $0$ to $L$; the shared setup on ' +
        'the overview page defines the spline, $s$, and $L$ exactly. ' +
        'Only the timing $s(t)$ is free. The chain rule turns joint velocity and ' +
        'acceleration into path quantities:</p>' +
        "$$\\dot q = q'(s)\\,\\dot s, \\qquad \\ddot q = q'(s)\\,\\ddot s + q''(s)\\,\\dot s^2.$$" +
        '<p>With the squared path speed $x = \\dot s^2$ and the path acceleration ' +
        '$u = \\ddot s$, every limit becomes linear in $(u, x)$. Squaring the velocity ' +
        'limit keeps it linear, and $x$ cannot be negative:</p>' +
        "$$q_j'(s)^2\\,x \\le \\dot q_{j,\\max}^2, \\qquad " +
        "|q_j'(s)\\,u + q_j''(s)\\,x| \\le \\ddot q_{j,\\max}, \\qquad x \\ge 0.$$" +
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
        'Stage $i$ must meet the limits at both of its ends: at $s_i$ with $(u_i, x_i)$, and ' +
        'at $s_{i+1}$ with $(u_i, x_i + 2\\Delta_i u_i)$. Together with ' +
        '$x_i + 2\\Delta_i u_i \\in K_{i+1}$, every condition is a half-plane in ' +
        '$(u_i, x_i)$, so the lowest and highest such $x_i$ come from two small linear ' +
        'programs.</p>' +
        '<p>Those programs have only two variables, so they can be solved exactly without a ' +
        'general solver. Each row $a u + b x \\in [l, h]$ with $a \\ne 0$ bounds $u$ between two ' +
        'lines in $x$: $u \\ge (l - b x)/a$ and $u \\le (h - b x)/a$, with the sides swapped ' +
        'when $a < 0$. Rows with $a = 0$, such as the velocity limits at $s_i$, bound $x$ directly; at $s_{i+1}$ ' +
        'the same limits involve $x_i + 2\\Delta_i u$ and so get $a \\ne 0$. Some ' +
        '$u$ exists exactly when every lower line lies below every upper line, so each pair of ' +
        'a lower and an upper line cuts the $x$ range at their crossing. A parallel pair, ' +
        'such as the two sides of one row, never crosses: it either holds for every $x$ or ' +
        'for none, and in the second case the stage is infeasible. Eliminating $u$ this ' +
        'way leaves an interval of $x$, which is $K_i$; an empty interval means the goal ' +
        'cannot be reached, and the page reports the algorithm as failed.</p>',
    },
    {
      heading: 'Why the greedy forward pass is fast and (nearly) optimal',
      body:
        '<p>Once every $K_i$ is known, the forward pass never needs to look ahead: any ' +
        '$x_{i+1}$ inside $K_{i+1}$ is guaranteed to have a way out. So at each stage it ' +
        'takes the largest $u_i$ that keeps $x_{i+1}$ inside $K_{i+1}$. Larger $x$ means ' +
        'shorter time. Pham and Pham prove that this greedy choice reaches the optimum of ' +
        'the same discretized problem for a small enough grid when the path has no ' +
        "zero-inertia points, where some $q_j'(s)$ crosses zero. Where such points exist, " +
        'the extra time is at most $O(\\Delta)$. The figure path has them: joint 2 reverses ' +
        'twice, which is why the greedy pass is not exactly optimal. The Convex page ' +
        'computes the discrete optimum directly. On the figure below, the greedy pass takes ' +
        '6.495827 s against the optimum of 6.495824 s, a gap of a few microseconds. ' +
        'The resulting profile is the same bang-bang curve that numerical ' +
        'integration finds: full acceleration, then full braking, touching the maximum ' +
        'velocity curve where a limit is active.</p>',
    },
  ],
  steps: [
    'Fit the spline through the waypoints and build the grid, as in the shared setup on the ' +
      'overview page ($N = 100$ uniform intervals plus breakpoints).',
    "At each grid point, evaluate $q'$ and $q''$ and write every velocity and acceleration " +
      'limit as a row $a u + b x \\in [l, h]$.',
    'Set $K_N = \\{0\\}$. For $i = N - 1$ down to $0$, solve two linear programs for the ' +
      'lowest and highest $x_i$ that meet the limits at both ends of stage $i$ and step into ' +
      '$K_{i+1}$. Stop with an error if $K_i$ is empty.',
    'Project the start joint velocity onto the path to get $x_0$ (zero from rest) and clip ' +
      'it into $K_0$. A robot that already moves too fast to stop in time is slowed to the ' +
      'fastest controllable speed.',
    'For $i = 0$ to $N - 1$, with $x_i$ now known, every condition of stage $i$ is an ' +
      'interval of $u_i$. Take the largest $u_i$ in their intersection with ' +
      '$x_i + 2\\Delta_i u_i \\in K_{i+1}$, set $x_{i+1} = x_i + 2\\Delta_i u_i$, and clip ' +
      '$x_{i+1}$ into $K_{i+1}$ against rounding.',
    'Convert the speeds into times with $t_{i+1} - t_i = 2\\Delta_i / (\\sqrt{x_i} + \\sqrt{x_{i+1}})$.',
  ],
  implementation: [
    'The path is a cubic spline through the waypoints, parameterized by chord length, the ' +
      'same path that Convex, NI, and the fixed-shape baselines use.',
    'Each stage enforces the limits at both of its ends, with $u_i$ held constant between ' +
      'them. The original library calls this the interpolation scheme. The limits hold at ' +
      'the grid points only: between them, on a curved path, the joint acceleration can ' +
      'overshoot its limit slightly.',
    'Each two-variable linear program is solved exactly by eliminating $u$, as described ' +
      'above, instead of calling a general LP solver.',
    'Only kinematic limits are modeled. The original also handles torque limits, ' +
      'which are linear in $(u, x)$ in the same way.',
    'A short spline segment always gets at least eight grid intervals.',
  ],
  strengths: [
    'Time-optimal up to the grid resolution, with a guarantee instead of a heuristic.',
    'Robust: no switch points to search for and no special cases at dynamic singularities.',
    'Fast: each stage costs $O(m^2)$ for $m$ constraint rows with the pairwise elimination ' +
      'used here, or $O(m)$ with an LP method that scales better, and $m$ is small for a ' +
      'robot arm. The whole run takes about a millisecond here.',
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
