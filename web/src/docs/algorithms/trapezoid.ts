import type { AlgorithmDoc } from '../types';

export const TRAPEZOID_DOC: AlgorithmDoc = {
  slug: 'trapezoid',
  shortName: 'Trapezoid',
  overview:
    'Trapezoid is the industrial baseline: along the same spline as TOPP-RA, the path speed ' +
    'rises at a constant rate, cruises, and falls at a constant rate. This is the linear ' +
    'segment with parabolic blends (LSPB) that most robot controllers use. Only the duration ' +
    'and the blend length are chosen, so it is simple and fairly quick, but the acceleration ' +
    'jumps at the corners of the trapezoid.',
  sections: [
    {
      heading: 'A fixed shape stretched in time',
      body:
        '<p>The path $q(s)$ with $s \\in [0, L]$ is the same spline that TOPP-RA uses, as ' +
        'defined in the shared setup on the overview page. A ' +
        'fixed-shape time scaling sets $s(t) = L\\,\\sigma(t / T)$ for a shape $\\sigma$ ' +
        'chosen in advance. Here $\\sigma$ has one parameter, the blend $r$ of the next ' +
        'section, and for a given $r$ only the duration $T$ is left. With $\\tau = t / T$, the joint ' +
        'velocity and acceleration are</p>' +
        "$$\\dot q = q'(s)\\,\\frac{L\\,\\sigma'(\\tau)}{T}, \\qquad " +
        "\\ddot q = q'(s)\\,\\frac{L\\,\\sigma''(\\tau)}{T^2} + " +
        "q''(s)\\,\\frac{L^2\\,\\sigma'(\\tau)^2}{T^2},$$" +
        '<p>so they scale as $1/T$ and $1/T^2$. The smallest $T$ that keeps every joint ' +
        'within its limits is therefore a closed-form maximum over sampled points, the ' +
        'larger of the worst velocity ratio and the square root of the worst acceleration ' +
        'ratio.</p>',
    },
    {
      heading: 'The trapezoidal shape',
      body:
        '<p>The blend fraction $r \\in (0, 1/2]$ sets how much of the time is spent ' +
        'speeding up, and the same share is spent braking. With the peak speed ' +
        '$c = 1/(1-r)$ and the path acceleration $a = c / r = 1/(r(1-r))$, the shape is</p>' +
        '$$\\sigma(\\tau) = \\begin{cases} \\tfrac12 a\\,\\tau^2 & \\tau < r \\\\ ' +
        'c\\,(\\tau - r/2) & r \\le \\tau \\le 1 - r \\\\ ' +
        '1 - \\tfrac12 a\\,(1 - \\tau)^2 & \\tau > 1 - r, \\end{cases}$$' +
        "<p>with $\\sigma' = a\\tau$, $c$ and $a(1 - \\tau)$ and $\\sigma'' = a$, $0$ and " +
        '$-a$ on the three pieces. Exactly at $\\tau = r$ and $\\tau = 1 - r$, the code ' +
        "takes the middle piece, so $\\sigma'' = 0$ there; at $\\tau = 0$ and $1$ it " +
        'takes the blends. At $r = 1/2$ the cruise vanishes and the profile becomes a ' +
        'triangle.</p>' +
        '<p>Constant path acceleration $\\ddot s$ makes $\\dot s^2$ grow linearly in $s$, ' +
        'so the path speed rises as $\\dot s = \\sqrt{2\\ddot s\\,s}$, a parabola lying on ' +
        'its side. In the phase plane, which plots $\\dot s$, the profile is a rounded ' +
        'rise, a flat cruise, and a mirrored fall.</p>',
    },
    {
      heading: 'Choosing the blend, and the price of corners',
      body:
        '<p>The blend trades velocity against acceleration. A short blend keeps the peak ' +
        'speed $1/(1-r)$ close to the average, which helps when a velocity limit binds, ' +
        'but needs the large path acceleration $1/(r(1-r))$. A long blend does the ' +
        'opposite. For a single joint the best $r$ has a closed form; along a curved path ' +
        'the binding joint and limit change from point to point, so the demo scans $r$ ' +
        'and keeps the one with the shortest $T$.</p>' +
        '<p>The cruise is flatter than the bell of the quintic, so the trapezoid is ' +
        'faster than min-jerk when velocity binds. The price is at the four corners of ' +
        'the trapezoid, $\\tau = 0, r, 1 - r, 1$: the path acceleration steps there, so ' +
        'the joint acceleration jumps and the jerk is unbounded. TOPP-RA also has steps, ' +
        'but it uses them to run at the limits; the trapezoid has them and still runs ' +
        'below the limits on most of the path.</p>',
    },
  ],
  steps: [
    'Fit the spline through the waypoints and measure its length $L$.',
    'For a candidate blend $r$, sample $\\tau$ on a uniform grid plus the $\\tau$ of every ' +
      'spline knot, and compute the joint velocity and acceleration for $T = 1$.',
    'Set $T(r)$ to the larger of the worst velocity ratio and the square root of the worst ' +
      'acceleration ratio.',
    'Scan 25 values of $r$ evenly over $[0.02, 0.5]$, endpoints included, so the step is ' +
      '$0.02$. Keep the $r_1$ with the smallest $T(r)$, the smallest $r$ on a tie.',
    'Scan 17 evenly spaced values over $[\\max(r_1 - 0.02, 0.01),\\ \\min(r_1 + 0.02, 0.5)]$, ' +
      'endpoints included, and keep the best in the same way. Only these 17 values compete. ' +
      'They contain $r_1$ itself, up to rounding, except when $r_1 = 0.02$: then the range is ' +
      '$[0.01, 0.04]$ and $0.02$ is not on it.',
    'Play back $q(L\\,\\sigma(t / T))$ for $t \\in [0, T]$ with the chosen $r$ and $T$.',
  ],
  implementation: [
    'The path is the cubic spline by chord length that TOPP-RA uses, so both trace the same ' +
      'curve in joint space.',
    'One trapezoid spans the whole spline. The textbook LSPB blends per joint between ' +
      'consecutive waypoints; here the robot never slows down at a waypoint.',
    'The jerk limit is ignored, since the jerk of this shape is unbounded anyway.',
    'The scans need no unimodality in $r$; each candidate costs one pass over the samples.',
    'The uniform $\\tau$ grid has as many intervals as the path grid of the other methods, ' +
      '100 on this page, and limits are checked only at the samples. The knot $\\tau$ values ' +
      'come from bisecting $\\sigma(\\tau) = s_k / L$.',
    'At $\\tau = r$ and $\\tau = 1 - r$ the code evaluates the cruise piece, so the ' +
      'acceleration of the blend is checked at the neighboring sample instead.',
    "The phase plane plots $\\dot s = L\\,\\sigma'(\\tau)/T$ at each point of the path grid.",
    'The motion always starts and ends at rest. A nonzero start velocity is ignored, so a ' +
      'replan makes the speed jump to zero.',
  ],
  strengths: [
    'The profile robot controllers and PLCs already use, so it is familiar and well supported.',
    'Respects velocity and acceleration limits with a closed-form duration.',
    'Faster than min-jerk, because it cruises near the limit instead of peaking once.',
    'Follows the planned path exactly and needs only 42 cheap evaluations of $T$.',
  ],
  weaknesses: [
    'About 1.8 times slower than TOPP-RA on the comparison page’s 6-axis arm, because one shape must fit the ' +
      'hardest point of the path.',
    'The acceleration jumps at the corners of the trapezoid, so the jerk is unbounded and the ' +
      'robot jolts there.',
    'Rest-to-rest only: it cannot continue a moving start state.',
  ],
  useWhen:
    'You want a simple, predictable motion that any controller can reproduce, and neither ' +
    'the fastest time nor bounded jerk matters, or as a baseline for the faster methods.',
  figureGuide:
    'Trapezoid takes 8.53 s against 6.50 s for TOPP-RA, about 1.3 times as long on this two-joint path ' +
    '(the 1.8 times of the ratings comes from the 6-axis arm), ' +
    'with a blend of about a quarter of the time at each end. The joint-space curve lies on the ' +
    'same spline as TOPP-RA. In the phase plane the curve rises along a sideways parabola, ' +
    'cruises flat, and falls the same way. The cruise touches the dashed maximum velocity curve ' +
    'in two places, where the velocity of joint 2 hits its limit, and runs below it elsewhere. ' +
    'In the joint 1 charts, the acceleration stays far inside its limits but steps at the ' +
    'corners of the trapezoid, and each step shows as a spike in the jerk chart, well beyond ' +
    'the dashed jerk limit.',
  references: [
    {
      citation:
        'K. M. Lynch and F. C. Park, Modern Robotics: Mechanics, Planning, and Control, ' +
        'Cambridge University Press, 2017. Chapter 9, Section 9.2 (trapezoidal motion profiles).',
      url: 'http://modernrobotics.org',
    },
    {
      citation:
        'M. W. Spong, S. Hutchinson, and M. Vidyasagar, Robot Modeling and Control, Wiley, ' +
        '2006. Linear segments with parabolic blends.',
    },
  ],
};
