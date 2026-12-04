import type { AlgorithmDoc } from '../types';

export const MIN_JERK_DOC: AlgorithmDoc = {
  slug: 'min-jerk',
  shortName: 'Min-jerk',
  overview:
    'Min-jerk is the textbook baseline: it moves along the same spline as TOPP-RA with one ' +
    'fixed, gentle speed curve, the quintic polynomial that minimizes jerk on a rest-to-rest ' +
    'move. Only the duration is free, and it is stretched until every limit holds. The motion ' +
    'is the smoothest of all, but the hardest point of the path sets the pace everywhere, so ' +
    'it is also the slowest.',
  sections: [
    {
      heading: 'A fixed shape with one free number',
      body:
        '<p>The path $q(s)$ with $s \\in [0, L]$ is the same spline that TOPP-RA uses, ' +
        'as defined in the shared setup on the overview page. ' +
        'Instead of searching for the best timing, a fixed-shape time scaling sets</p>' +
        '$$s(t) = L\\,\\sigma(t / T), \\qquad \\sigma(0) = 0,\\ \\sigma(1) = 1,$$' +
        '<p>for a shape $\\sigma$ chosen in advance, and only picks the duration $T$. ' +
        'With $\\tau = t / T$, every path derivative is a power of $1/T$ times a ' +
        'derivative of $\\sigma$:</p>' +
        "$$\\dot s = \\frac{L\\,\\sigma'(\\tau)}{T}, \\qquad " +
        "\\ddot s = \\frac{L\\,\\sigma''(\\tau)}{T^2}, \\qquad " +
        "s^{(3)} = \\frac{L\\,\\sigma'''(\\tau)}{T^3}.$$" +
        '<p>The chain rule gives the joint velocity, acceleration and jerk, where primes ' +
        'are derivatives along the path and $q^{(3)}$ is the jerk in time:</p>' +
        "$$\\dot q = q'\\,\\dot s, \\qquad \\ddot q = q'\\,\\ddot s + q''\\,\\dot s^2, " +
        "\\qquad q^{(3)} = q'\\,s^{(3)} + 3\\,q''\\,\\dot s\\,\\ddot s + q'''\\,\\dot s^3.$$" +
        '<p>Every term of $\\dot q$ carries one factor $1/T$, every term of $\\ddot q$ two, ' +
        'and every term of $q^{(3)}$ three. So at each $\\tau$, the joint velocity, ' +
        'acceleration and jerk scale exactly as $1/T$, $1/T^2$ and $1/T^3$.</p>',
    },
    {
      heading: 'The minimum-jerk shape',
      body:
        '<p>Flash and Hogan found that human reaching movements minimize the integral of ' +
        'squared jerk. For a move that starts and ends with zero velocity and acceleration, ' +
        'the minimizer is a quintic polynomial:</p>' +
        '$$\\sigma(\\tau) = 10\\tau^3 - 15\\tau^4 + 6\\tau^5.$$' +
        "<p>Its velocity is a symmetric bell that peaks at $\\sigma'(1/2) = 15/8$, and " +
        'its acceleration and jerk stay bounded everywhere, so the robot starts and stops ' +
        'without a jolt. The shape is minimum-jerk for the path coordinate $s$. On a ' +
        "curved path, the joint jerk also gains terms from $q''$ and $q'''$, so the " +
        'joints are smooth but not exactly minimum-jerk.</p>',
    },
    {
      heading: 'The shortest duration, and why it is long',
      body:
        '<p>Evaluate the joint quantities once with $T = 1$, and call them ' +
        '$\\dot q_j^{1}$, $\\ddot q_j^{1}$ and $q_j^{(3),1}$. The scaling laws then give ' +
        'the smallest feasible duration in closed form, as a maximum over joints $j$ and ' +
        'sampled times $\\tau_k$:</p>' +
        '$$T = \\max_{j,k}\\ \\max\\left(\\frac{|\\dot q_j^{1}(\\tau_k)|}{\\dot q_{j,\\max}},\\ ' +
        '\\sqrt{\\frac{|\\ddot q_j^{1}(\\tau_k)|}{\\ddot q_{j,\\max}}},\\ ' +
        '\\sqrt[3]{\\frac{|q_j^{(3),1}(\\tau_k)|}{q^{(3)}_{j,\\max}}}\\right).$$' +
        '<p>One number stretches the whole motion, so the single hardest point decides it. ' +
        'Where a time-optimal method slows down only at that point, the quintic slows ' +
        'down everywhere. Its bell shape adds to the cost: the peak path speed is $15/8$ ' +
        'times the average, so when a velocity limit binds, most of the motion runs far ' +
        'below it.</p>',
    },
  ],
  steps: [
    'Fit the spline through the waypoints and measure its length $L$.',
    'Sample $\\tau$ at $N + 1$ evenly spaced points of $[0, 1]$, and add the $\\tau$ at which ' +
      'the motion reaches each spline knot, found by bisecting $\\sigma(\\tau) = s_k / L$.',
    'At each sample, compute the joint velocity, acceleration and jerk for $T = 1$.',
    'Divide them by the limits and take the maximum of the ratio, its square root and its ' +
      'cube root. That maximum is $T$.',
    'Play back $q(L\\,\\sigma(t / T))$ for $t \\in [0, T]$.',
  ],
  implementation: [
    'The path is the cubic spline by chord length that TOPP-RA uses, so both trace the same ' +
      'curve in joint space.',
    'The uniform $\\tau$ grid has as many intervals $N$ as the path grid of the other ' +
      "methods, 100 on this page. The knots are added because $q''$ of a cubic spline is " +
      'linear between knots, so its extremes sit at the knots, which a coarse $\\tau$ grid ' +
      'can step over at high path speed. The joint acceleration also depends on ' +
      "$q'\\,\\ddot s$, so this is a heuristic, not a guarantee.",
    "The jerk term needs $q'''$, which jumps at each knot. The knot sample lands on the knot " +
      "only up to rounding of the bisection, so it reads $q'''$ from whichever piece the " +
      'rounding falls in, the piece to the right when it lands exactly on the knot. The other ' +
      'side is checked only at the neighboring uniform samples.',
    'The spline rejects repeated consecutive waypoints, so $L > 0$ and $\\tau = s / L$ is ' +
      'always defined.',
    'Limits are checked only at the samples, so a tiny overshoot between samples is possible.',
    'The jerk limit is enforced when the problem sets one. Without one, only velocity and ' +
      'acceleration decide $T$.',
    'The motion always starts and ends at rest. A nonzero start velocity is ignored, so a ' +
      'replan makes the speed jump to zero.',
    "The phase plane plots $\\dot s = L\\,\\sigma'(\\tau)/T$ at each point $s$ of the path " +
      'grid, with $\\tau$ found by bisecting $\\sigma(\\tau) = s / L$.',
  ],
  strengths: [
    'The smoothest motion here: velocity, acceleration and jerk are all continuous and bounded.',
    'Respects velocity, acceleration and jerk limits with a closed-form duration.',
    'Trivial to implement and to explain, and fast to compute.',
    'Follows the planned path exactly, unlike per-joint jerk-limited profiles.',
  ],
  weaknesses: [
    'The slowest method, about 3 times slower than TOPP-RA on the comparison page’s 6-axis arm.',
    'The hardest point of the path sets the pace for the whole motion.',
    'Rest-to-rest only: it cannot continue a moving start state.',
    'Minimum-jerk only along a straight line; on a curved path the joint jerk is not optimal.',
  ],
  useWhen:
    'You want the gentlest possible motion and time is cheap, for example to move a fragile ' +
    'or liquid payload, to mimic human reaching, or as a simple baseline to compare against.',
  figureGuide:
    'Min-jerk takes 12.07 s against 6.50 s for TOPP-RA, about 1.9 times as long on this two-joint path; the 3 times of the ' +
    'ratings comes from the 6-axis arm. ' +
    'The joint-space curve lies on the same spline as TOPP-RA, and its dots crowd near both ends ' +
    'and spread out in the middle. In the phase plane the curve is one smooth hump that touches ' +
    'the dashed maximum velocity curve once, near the middle of the path, where the velocity ' +
    'of joint 2 hits its limit; everywhere else it runs well below the curve that TOPP-RA ' +
    'rides. The joint 1 charts show a bell-shaped velocity and an acceleration far inside the ' +
    'dashed limits, and the jerk stays close to zero, because joint 2 sets the duration.',
  references: [
    {
      citation:
        'T. Flash and N. Hogan, "The coordination of arm movements: an experimentally ' +
        'confirmed mathematical model," Journal of Neuroscience, 5(7):1688-1703, 1985.',
      url: 'https://doi.org/10.1523/JNEUROSCI.05-07-01688.1985',
    },
    {
      citation:
        'K. M. Lynch and F. C. Park, Modern Robotics: Mechanics, Planning, and Control, ' +
        'Cambridge University Press, 2017. Chapter 9, Section 9.2 (time scaling).',
      url: 'http://modernrobotics.org',
    },
  ],
};
