import type { AlgorithmDoc } from '../types';

export const NUMERICAL_INTEGRATION_DOC: AlgorithmDoc = {
  slug: 'ni',
  shortName: 'NI',
  overview:
    'Numerical integration (NI) is the classical way to the fastest timing along a path. ' +
    'It draws curves in the phase plane, accelerating as hard as possible forward and ' +
    'braking as hard as possible backward, from the start, the goal, and special switch ' +
    'points on the maximum velocity curve. The lowest of these curves at each point is the ' +
    'time-optimal profile.',
  sections: [
    {
      heading: 'Bang-bang curves in the phase plane',
      body:
        '<p>NI works with the same $(u, x)$ constraints as TOPP-RA, along the path $q(s)$ ' +
        'with $s \\in [0, L]$. At a point $(s, x)$ of the phase plane, the limits leave an ' +
        'interval of admissible path accelerations $u_{\\min}(s, x) \\le u \\le u_{\\max}(s, x)$. ' +
        'The maximum velocity curve (MVC) is the largest $x$ at each $s$ that obeys the ' +
        "velocity caps $x \\le \\dot q_{j,\\max}^2 / q_j'(s)^2$ and still leaves that " +
        'interval nonempty. Above it, either a joint moves too fast or no acceleration keeps ' +
        'every joint within its limits.</p>' +
        '<p>Because $dx/ds = 2u$, these bounds limit the slope of any profile. Two kinds of ' +
        'curve are extreme:</p>' +
        '$$\\frac{dx}{ds} = 2\\,u_{\\max}(s, x) \\;\\; \\text{(accelerate)}, \\qquad ' +
        '\\frac{dx}{ds} = 2\\,u_{\\min}(s, x) \\;\\; \\text{(brake)}.$$' +
        '<p>The fastest motion keeps $x$ as high as possible, so it is built from pieces of ' +
        'these two curves, plus stretches along the MVC where a limit stays active. ' +
        'This is the <em>bang-bang</em> structure that Bobrow et al. and Shin and McKay ' +
        'established in 1985.</p>',
    },
    {
      heading: 'Switch points',
      body:
        '<p>The construction integrates forward with $u_{\\max}$ from the start and backward ' +
        'with $u_{\\min}$ from the goal $(L, 0)$. If the two curves cross below the MVC, ' +
        'their crossing is the single switch from accelerating to braking, and the job is ' +
        'done. Otherwise the forward curve runs into the MVC, and the algorithm must find ' +
        'where along the MVC the profile can leave it again. Such a <em>switch point</em> is ' +
        'a point where a braking curve just touches the MVC, or where the MVC jumps or has ' +
        'a corner. From each switch point it integrates backward until the curve meets the ' +
        'earlier one, and forward until the next contact with the MVC.</p>' +
        '<p>Finding switch points is the hard part. Pfeiffer and Johanni showed that corners ' +
        'of the MVC can be switch points. At <em>singular</em> points, where the coefficient ' +
        "of $u$ in an active constraint vanishes, such as $q_j'(s) = 0$, the bounds " +
        '$u_{\\min}$ and $u_{\\max}$ become ill-defined and naive integration chatters. ' +
        'Shiller and Lu, and later Pham (2014), added the special cases that make NI ' +
        'reliable there.</p>',
    },
    {
      heading: 'Why the lower envelope is optimal',
      body:
        '<p>Every feasible profile lies under the MVC. A feasible profile cannot climb faster ' +
        'than the accelerating curve or fall faster than the braking curve. So an ' +
        'accelerating curve that starts on or above a feasible profile never drops below it ' +
        'going forward, and a braking curve never drops below it going backward. Each curve ' +
        'is therefore an upper bound on every feasible profile, and so is their lower ' +
        'envelope. With the right switch points, the envelope is itself feasible, so no ' +
        'profile can be faster: it is the time-optimal one.</p>' +
        '<p>The argument holds for the continuous curves, which cannot cross. On a grid, a ' +
        'step can break it. Where $u_{\\max}$ falls steeply as $x$ grows, a step of length ' +
        '$\\Delta_i$ from a higher $x_i$ can land at a lower $x_{i+1}$, so a curve started ' +
        'higher can end up below a feasible profile. The step shrinks with the grid, and so ' +
        'does the effect.</p>',
    },
  ],
  steps: [
    'Fit the path, place the grid, and compute the stage MVC $\\bar x_i$ at every grid point.',
    'Start curves: an accelerating one at $(s_0, \\min(x_{\\text{start}}, \\bar x_0))$, a ' +
      'braking one at $(s_N, 0)$, and one of each at $(s_i, \\bar x_i)$ for every grid ' +
      'index $i$ with $0 < \\bar x_i < \\infty$.',
    'Step every accelerating curve forward with its largest admissible $u_i$, and every ' +
      'braking curve backward to its largest admissible predecessor, until it leaves the ' +
      'grid or ends.',
    'Take $x_i = \\min(\\bar x_i, \\text{every curve defined at } i)$ as the profile. Fail if ' +
      'some grid point has no curve.',
    'Convert the speeds into times with $t_{i+1} - t_i = 2\\Delta_i / (\\sqrt{x_i} + \\sqrt{x_{i+1}})$.',
  ],
  implementation: [
    'The path, grid, and start speed follow the shared setup on the overview page, as for ' +
      'TOPP-RA and Convex.',
    'The demo replaces the switch-point search of the original with brute force: the ' +
      'steps above start curves from every grid point on the MVC, and the true switch ' +
      'points, to grid resolution, are among the starts. That also removes the special ' +
      'cases for singular points, at a cost of $O(N^2)$ steps instead of $O(N)$. Here it ' +
      'takes about 3 times as long as TOPP-RA at 100 intervals and about 10 times as long ' +
      'at 400.',
    'The stage MVC $\\bar x_i$, for $i < N$, is the largest $x_i$, within the velocity cap ' +
      'at $s_i$ and at least 0, for which one constant $u_i$ meets the acceleration limits ' +
      'at $s_i$ with $x_i$ and at $s_{i+1}$ with $x_i + 2\\Delta_i u_i$. The demo solves ' +
      'that two-variable LP exactly, as on the TOPP-RA page. $\\bar x_N$ uses the limits at ' +
      '$s_N$ alone.',
    'A forward step takes the largest $u_i$ that these stage limits allow at the known ' +
      '$x_i$ and sets $x_{i+1} = x_i + 2\\Delta_i u_i$. The stage limits leave out the ' +
      'velocity cap at $s_{i+1}$. That cap enters through the test against ' +
      '$\\bar x_{i+1}$, which lies under it.',
    'A backward step knows $x_{i+1}$ but not $x_i$. It substitutes ' +
      '$u_i = (x_{i+1} - x_i) / (2\\Delta_i)$ into every stage limit, at both ends, which ' +
      'turns each one into a bound on $x_i$ alone, and takes the largest $x_i$ that meets ' +
      'them all and the velocity cap at $s_i$. The largest predecessor is the one reached ' +
      'by the hardest admissible braking. Both steps are exact for the discretized ' +
      'problem, not Euler steps.',
    'A curve ends, and is undefined from there on, when no $u_i$ is admissible at its ' +
      'current $x$, or when its next value $v$ exceeds $\\bar x + 10^{-7}(1 + \\bar x)$. ' +
      'A value within that tolerance is kept unclipped, and the curve continues from it; ' +
      'only the final minimum with $\\bar x_i$ clips the profile.',
    'If the robot cannot stop in time from the capped start speed, the braking curves cut ' +
      '$x_0$ further down, so the path speed jumps down at $t = 0$, as with TOPP-RA’s clip.',
    'Only kinematic limits are modeled. The original also handles torque limits.',
  ],
  strengths: [
    'The classical method gives the exact bang-bang optimum when it succeeds; the grid ' +
      'version here can land slightly below it.',
    'Very fast when switch points are found directly: the cost is roughly linear in the ' +
      'number of grid points.',
    'The phase plane gives a clear picture of why the optimum looks the way it does.',
    'Accepts any start and end speed, so it replans smoothly while the robot moves.',
  ],
  weaknesses: [
    'Hard to implement correctly: switch points and dynamic singularities need careful ' +
      'special-case code, and small numerical errors can make the integration fail.',
    'Bang-bang: the acceleration jumps between its extremes, so jerk is unbounded.',
    'Handles only constraints linear in $(u, x)$. Jerk limits do not fit.',
    'On a coarse grid, a curve started high on the MVC can overshoot downward in its first ' +
      'step and pull the envelope below the optimum, as on this page.',
  ],
  useWhen:
    'You want to understand where the time-optimal profile comes from, or you already have a ' +
    'mature implementation such as the TOPP library. For new work, TOPP-RA gives the same ' +
    'result with less fragile code, and the TOPP README itself recommends it.',
  figureGuide:
    'NI and TOPP-RA share the path and the dashed maximum velocity curve, and their profiles ' +
    'mostly coincide. Look in the phase plane just after the profile leaves the MVC, near ' +
    '34% and 72% of the path. There the maximum acceleration is negative and falls steeply ' +
    'with speed, so an accelerating curve started on the MVC, above the profile, one grid ' +
    'point earlier overshoots downward in a single step. The NI curve drops below the ' +
    'muted TOPP-RA curve ' +
    'and needs several stages to climb back. That gap makes NI take 6.53 s instead of ' +
    '6.50 s; on a grid of 400 intervals it shrinks to a few milliseconds. The acceleration ' +
    'chart shows the same bang-bang steps.',
  references: [
    {
      citation:
        'J. E. Bobrow, S. Dubowsky, and J. S. Gibson, "Time-optimal control of robotic ' +
        'manipulators along specified paths," International Journal of Robotics Research, ' +
        '4(3):3-17, 1985.',
      url: 'https://doi.org/10.1177/027836498500400301',
    },
    {
      citation:
        'K. G. Shin and N. D. McKay, "Minimum-time control of robotic manipulators with ' +
        'geometric path constraints," IEEE Transactions on Automatic Control, ' +
        '30(6):531-541, 1985.',
      url: 'https://doi.org/10.1109/TAC.1985.1104009',
    },
    {
      citation:
        'F. Pfeiffer and R. Johanni, "A concept for manipulator trajectory planning," IEEE ' +
        'Journal of Robotics and Automation, 3(2):115-123, 1987.',
      url: 'https://doi.org/10.1109/JRA.1987.1087090',
    },
    {
      citation:
        'Z. Shiller and H.-H. Lu, "Computation of path constrained time optimal motions with ' +
        'dynamic singularities," ASME Journal of Dynamic Systems, Measurement, and Control, ' +
        '114(1):34-40, 1992.',
      url: 'https://doi.org/10.1115/1.2896505',
    },
    {
      citation:
        'Q.-C. Pham, "A general, fast, and robust implementation of the time-optimal path ' +
        'parameterization algorithm," IEEE Transactions on Robotics, 30(6):1533-1540, 2014.',
      url: 'https://arxiv.org/abs/1312.6533',
    },
    {
      citation: 'TOPP: the C++ and Python library of Pham (2014), no longer maintained.',
      url: 'https://github.com/quangounet/TOPP',
    },
  ],
};
