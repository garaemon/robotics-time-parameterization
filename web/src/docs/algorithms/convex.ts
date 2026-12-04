import type { AlgorithmDoc } from '../types';

export const CONVEX_DOC: AlgorithmDoc = {
  slug: 'convex',
  shortName: 'Convex',
  overview:
    'Convex optimization writes the whole timing problem as one convex program and hands it ' +
    'to a solver. In the squared path speed $x = \\dot s^2$, the travel time is a convex ' +
    'function and every joint limit is linear, so the solver returns the global optimum or ' +
    'proves that none exists. It reaches the same answer as TOPP-RA, more slowly, but any ' +
    'extra convex constraint or cost fits in without new theory.',
  sections: [
    {
      heading: 'Travel time is convex in the squared speed',
      body:
        '<p>The method starts from the same $(u, x)$ constraints as TOPP-RA, with ' +
        '$x = \\dot s^2$ and $u = \\ddot s$ along the path $q(s)$, $s \\in [0, L]$. ' +
        'Verscheure et al. observed that the travel time</p>' +
        '$$T = \\int_0^L \\frac{ds}{\\sqrt{x(s)}}$$' +
        '<p>is a convex function of $x$, because $1/\\sqrt{x}$ is convex for $x > 0$. ' +
        'On the grid $s_0, \\dots, s_N$, holding $u_i$ constant over each stage makes ' +
        '$\\sqrt{x}$ grow linearly in time, and the travel time becomes a sum of exact stage ' +
        'times:</p>' +
        '$$T = \\sum_{i=0}^{N-1} \\frac{2\\Delta_i}{\\sqrt{x_i} + \\sqrt{x_{i+1}}}.$$' +
        '<p>Each term is convex: the denominator is concave and positive, and $1/y$ is ' +
        'convex and decreasing. The stage acceleration is no longer a free variable, since ' +
        '$u_i = (x_{i+1} - x_i) / (2\\Delta_i)$ is linear in $x$. Every joint limit is ' +
        'therefore a linear inequality in the neighboring pair $(x_i, x_{i+1})$.</p>',
    },
    {
      heading: 'A second-order cone program',
      body:
        '<p>The whole problem is one program in the $N + 1$ unknowns $x_0, \\dots, x_N$:</p>' +
        '$$\\min_{x} \\sum_{i=0}^{N-1} \\frac{2\\Delta_i}{\\sqrt{x_i} + \\sqrt{x_{i+1}}} ' +
        '\\quad \\text{s.t.} \\quad \\text{limits at } s_i \\text{ and } s_{i+1}, \\;\\; ' +
        'x_0 = \\dot s_0^2, \\;\\; x_N = 0.$$' +
        '<p>Standard solvers do not accept square roots directly. Verscheure et al. add ' +
        'helper variables $c_i \\le \\sqrt{x_i}$, written as $c_i^2 \\le x_i$, and ' +
        '$d_i \\ge 1 / (c_i + c_{i+1})$. Both are second-order cone constraints, so the ' +
        'program becomes a <em>second-order cone program</em> (SOCP). Interior-point ' +
        'solvers handle SOCPs reliably: they return the global optimum, or a certificate ' +
        'that no motion meets the limits.</p>' +
        '<p>Torque limits are also linear in $(u, x)$, so they fit the same program. ' +
        'The paper also extends the objective with convex energy terms, such as the ' +
        'integral of squared torque, which trade time against effort.</p>',
    },
    {
      heading: 'Same answer as TOPP-RA, at a higher price',
      body:
        '<p>With the limits enforced at both ends of every stage, the convex program and ' +
        'TOPP-RA solve the same discretized problem, and on this page both take 6.50 s. ' +
        'They differ in how much structure they use. TOPP-RA knows that a larger $x$ is ' +
        'always better and settles each stage with a two-variable linear program. ' +
        'A general solver does not know that. It optimizes all $N + 1$ speeds together, ' +
        'with tens of Newton steps, and each step solves a linear system over the whole ' +
        'path.</p>' +
        '<p>That generality is the point. A Cartesian speed limit, a convex cost, or any ' +
        'constraint that keeps the program convex can be added in one line. Jerk limits ' +
        'are the exception: they involve $du/ds$ and are not convex in $x$, which needs ' +
        'sequential convex programming instead.</p>',
    },
  ],
  steps: [
    'Fit the path through the waypoints and place a grid of $N + 1$ points along it.',
    'Substitute $u_i = (x_{i+1} - x_i) / (2\\Delta_i)$ and write every velocity and ' +
      'acceleration limit at both ends of each stage as a linear inequality in $x$.',
    'Fix $x_0$ to the squared start speed, clipped down if the robot cannot stop in time, ' +
      'and fix $x_N = 0$.',
    'Minimize $\\sum_i 2\\Delta_i / (\\sqrt{x_i} + \\sqrt{x_{i+1}})$ under these ' +
      'constraints with a convex solver.',
    'Convert the speeds into times with $t_{i+1} - t_i = 2\\Delta_i / (\\sqrt{x_i} + \\sqrt{x_{i+1}})$.',
  ],
  implementation: [
    'The path is the same cubic spline as TOPP-RA and NI, and the limits hold at both ends ' +
      'of every stage, exactly as in TOPP-RA.',
    'The Python library states the SOCP in CVXPY and solves it with Clarabel. No such ' +
      'solver runs in the browser, so the web demo solves the same program with its own ' +
      'log-barrier interior-point method.',
    'The barrier method minimizes $\\tau T(x) - \\sum_k \\log(\\text{slack}_k)$ with damped ' +
      'Newton steps, then multiplies the weight $\\tau$ by 20. It stops when the number of ' +
      'constraints divided by $\\tau$ falls below $10^{-9}$ s.',
    'Every term couples only $x_i$ and $x_{i+1}$, so the Newton system is tridiagonal and ' +
      'each step costs $O(N)$.',
    'A barrier method must start strictly inside the feasible set. The demo builds ' +
      'TOPP-RA’s controllable sets, takes the greedy profile, and shrinks its inner speeds ' +
      'until every inequality is strict. If no shrink works, for example when the start ' +
      'speed sits on the edge of the controllable set, it returns the greedy profile.',
    'The same controllable sets clip a start speed that is too fast to stop in time.',
    'Only kinematic limits are modeled, although torque limits would fit the same program.',
  ],
  strengths: [
    'Globally optimal for the grid, with a certificate of infeasibility when no motion exists.',
    'Flexible: any extra convex constraint or cost keeps the problem solvable.',
    'Uses off-the-shelf solvers instead of special-purpose code.',
    'Starts from any path speed, so it replans smoothly while the robot moves.',
  ],
  weaknesses: [
    'The slowest of the time-optimal methods: on this page about 20 times slower than ' +
      'TOPP-RA, and the gap grows with the grid size.',
    'Bang-bang like TOPP-RA: the acceleration jumps between its limits, so jerk is unbounded.',
    'Jerk and torque-rate limits are not convex and need sequential convex programming.',
    'The result is only as fine as the grid, like every grid-based method.',
  ],
  useWhen:
    'You need constraints or costs beyond plain joint limits, such as a Cartesian speed ' +
    'limit or an energy term, the computation can run offline or with time to spare, and a ' +
    'convex solver is already at hand.',
  figureGuide:
    'Convex and TOPP-RA solve the same discretized problem, so their curves coincide and ' +
    'both finish in 6.50 s. In the phase plane, the solid line lies on top of the muted ' +
    'TOPP-RA line and shares its dashed maximum velocity curve. The acceleration chart shows ' +
    'the same bang-bang steps between the dashed limits, and the jerk chart the same spikes ' +
    'at every switch. The two methods differ only in compute time, which the figures do not ' +
    'show.',
  references: [
    {
      citation:
        'D. Verscheure, B. Demeulenaere, J. Swevers, J. De Schutter, and M. Diehl, ' +
        '"Time-optimal path tracking for robots: A convex optimization approach," IEEE ' +
        'Transactions on Automatic Control, 54(10):2318-2327, 2009.',
      url: 'https://doi.org/10.1109/TAC.2009.2028959',
    },
    {
      citation:
        'T. Lipp and S. Boyd, "Minimum-time speed optimisation over a fixed path," ' +
        'International Journal of Control, 87(6):1297-1311, 2014. Solves the problem with a ' +
        'structure-exploiting log-barrier method.',
      url: 'https://doi.org/10.1080/00207179.2013.875224',
    },
    {
      citation:
        'F. Debrouwere, W. Van Loock, G. Pipeleers, Q. Tran Dinh, M. Diehl, J. De Schutter, ' +
        'and J. Swevers, "Time-optimal path following for robots with convex-concave ' +
        'constraints using sequential convex programming," IEEE Transactions on Robotics, ' +
        '29(6):1485-1495, 2013.',
      url: 'https://doi.org/10.1109/TRO.2013.2277565',
    },
    {
      citation:
        'S. Boyd and L. Vandenberghe, Convex Optimization, Cambridge University Press, 2004. ' +
        'Chapter 11 describes the barrier method.',
      url: 'https://web.stanford.edu/~boyd/cvxbook/',
    },
  ],
};
