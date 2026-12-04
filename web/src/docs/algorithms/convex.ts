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
        '$d_i \\ge 1 / (c_i + c_{i+1})$, and minimize $\\sum_i 2\\Delta_i d_i$. Both ' +
        'helper constraints are second-order cone constraints, so the program becomes a ' +
        '<em>second-order cone program</em> (SOCP). Interior-point ' +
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
        'TOPP-RA target the same discretized problem, and on this page both take 6.50 s. ' +
        'The convex program returns its exact optimum. The TOPP-RA greedy pass is not ' +
        'exactly optimal for it, but close: here it is 3.4 microseconds slower at ' +
        '$N = 100$ (a relative gap of $5 \\times 10^{-7}$) and 0.5 microseconds slower at ' +
        '$N = 400$, and single $x_i$ differ by at most about $10^{-3}$. ' +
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
    {
      heading: 'The barrier solver in this demo',
      body:
        '<p>The browser solver keeps $x_0$ and $x_N$ fixed and optimizes ' +
        '$x_1, \\dots, x_{N-1}$. Its inequalities are the acceleration limits at both ends ' +
        'of every stage, $x_i \\le$ the velocity cap wherever that cap is finite, and ' +
        '$x_i \\ge 0$. Inequalities that involve only $x_0$ and $x_N$ are dropped, and ' +
        '$m$ counts the rest. With $f_\\tau(x) = \\tau T(x) - \\sum_k \\log(\\text{slack}_k)$, ' +
        'it runs:</p>' +
        '<ol>' +
        '<li>Build TOPP-RA’s controllable sets and its greedy profile, which is feasible.</li>' +
        '<li>Find a strictly feasible start: scale $x_1, \\dots, x_{N-1}$ by $1 - \\sigma$ ' +
        'for $\\sigma = 1/2, 1/4, \\dots$ while $\\sigma > 10^{-6}$ (19 tries), and take the ' +
        'first candidate with every inequality strict. If none is, return the greedy ' +
        'profile unchanged.</li>' +
        '<li>Set $\\tau = 1$. While $m / \\tau > 10^{-9}$ s, minimize $f_\\tau$ from the ' +
        'current point, then multiply $\\tau$ by 20. The test comes before each round, so ' +
        'the last round uses the last $\\tau$ with $m / \\tau > 10^{-9}$ s, and the time it ' +
        'loses to the barrier is at most $m / \\tau$, between $10^{-9}$ and ' +
        '$2 \\times 10^{-8}$ s.</li>' +
        '<li>Each round takes Newton steps $\\Delta x$, the solution of ' +
        '$\\nabla^2 f_\\tau \\, \\Delta x = -\\nabla f_\\tau$, with the decrement ' +
        '$\\lambda^2 = -\\nabla f_\\tau \\cdot \\Delta x$. It stops when ' +
        '$\\lambda^2 / 2 < 10^{-12}$ or after 60 steps.</li>' +
        '<li>Each step length $t$ starts at 1 and halves until ' +
        '$f_\\tau(x + t\\Delta x) \\le f_\\tau(x) - 0.25\\, t \\lambda^2$, where a point ' +
        'outside the feasible set counts as infinite. Below $t = 10^{-12}$ the round ends.</li>' +
        '</ol>' +
        '<p>The fallback in step 2 happens when the first or last stage leaves no room. For ' +
        'example, a start speed clipped to the top of the controllable set already needs ' +
        'the hardest braking in stage 0, so any lower $x_1$ breaks the limit. An inner ' +
        '$x_i = 0$ also leaves no strict interior.</p>',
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
      'log-barrier interior-point method, listed step by step in the previous section.',
    'Every term couples only $x_i$ and $x_{i+1}$, so the Newton system is tridiagonal and ' +
      'each step costs $O(N)$.',
    'Both versions first run TOPP-RA’s backward pass. If some controllable set $K_i$ is ' +
      'empty, no motion meets the limits, and the run fails with an error before the ' +
      'solver starts. Otherwise the sets clip a start speed that is too fast to stop in time.',
    'Only kinematic limits are modeled, although torque limits would fit the same program.',
  ],
  strengths: [
    'Globally optimal for the grid. A general SOCP solver, such as Clarabel in the Python ' +
      'library, also proves infeasibility when no motion exists. The demo’s barrier method ' +
      'cannot; it relies on TOPP-RA’s backward pass for that.',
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
