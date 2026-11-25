# Time Parameterization for Robot Motion: A Survey

This document explains the time parameterization problem in robotics and
surveys the main families of methods that solve it.

## 1. The problem

### 1.1 What time parameterization means

A motion planner such as RRT, PRM, or CHOMP usually returns a **geometric
path**: a sequence of configurations, or a curve $q(s)$ in joint space, with no
timing information. A robot controller needs a **trajectory**: a configuration
for each instant of time, $q(t)$, together with velocities and accelerations.

Time parameterization converts the path into a trajectory. It chooses a
monotonically increasing scalar function $s(t)$ and sets:

$$
q(t) = q(s(t)), \quad s(0) = 0, \quad s(T) = 1.
$$

The geometry of the motion stays fixed. Only the speed along the path changes.
The classical TOPP papers (Bobrow et al., 1985; Shin and McKay, 1985) already
separate the path from its timing. Kant and Zucker (1986) named a related idea
the **path-velocity decomposition**: plan a path around static obstacles first,
then plan the velocity along that path to avoid moving obstacles.

### 1.2 Why the problem matters

A good time parameterization:

- Finishes the motion quickly, which raises throughput in industrial cells.
- Respects joint velocity, acceleration, jerk, and torque limits, so the
  controller can track the trajectory without saturating.
- Produces smooth motion, which reduces vibration and wear.
- Runs fast enough for replanning, sometimes inside a 1 ms control loop.

These goals conflict. The fastest trajectory pushes at least one constraint to
its limit at every instant, which tends to produce non-smooth (bang-bang)
motion.

### 1.3 Mathematical formulation

Differentiate $q(s(t))$ with respect to time:

$$
\dot q = q'(s)\,\dot s, \qquad
\ddot q = q'(s)\,\ddot s + q''(s)\,\dot s^2,
$$

where $q' = dq/ds$ and $q'' = d^2q/ds^2$ are known from the path geometry.

For a manipulator with dynamics
$\tau = M(q)\ddot q + \dot q^\top C(q)\dot q + g(q)$, substitution gives:

$$
\tau(s) = a(s)\,\ddot s + b(s)\,\dot s^2 + c(s),
$$

with $a = M q'$, $b = M q'' + q'^\top C q'$, and $c = g$.

Introduce the change of variables $x = \dot s^2$ and $u = \ddot s$. The robot
moves forward along the path, so $\dot s \ge 0$ and $\dot s = \sqrt{x}$. Then:

- $dx/ds = 2u$, so the dynamics in the $(s, x)$ plane are linear.
- Torque limits $\tau_{\min} \le a u + b x + c \le \tau_{\max}$ are linear in
  $(u, x)$.
- Joint velocity limits $|q'_i| \sqrt{x} \le \dot q_{i,\max}$ become upper
  bounds on $x$.
- Joint acceleration limits $|q'_i u + q''_i x| \le \ddot q_{i,\max}$ are linear
  in $(u, x)$.

The time-optimal path parameterization (TOPP) problem is then:

$$
\min_{x(\cdot),\,u(\cdot)} \; T = \int_0^1 \frac{ds}{\sqrt{x(s)}}
\quad \text{s.t.} \quad
\frac{dx}{ds} = 2u,\;
A(s)\begin{bmatrix}u\\x\end{bmatrix} \le d(s),\;
x(s) \ge 0,\;
x(0) = \dot s_0^2,\; x(1) = \dot s_1^2.
$$

The objective is convex in $x$ and every constraint is linear. This structure
explains why convex optimization and reachability analysis work well (see
Section 2).

### 1.4 The phase plane picture

Most classical results live in the **phase plane** $(s, \dot s)$:

- **Maximum velocity curve (MVC).** For each $s$, the constraints admit a
  feasible $u$ only when $\dot s$ is below some limit. The MVC plots that
  limit. A feasible trajectory must stay under the MVC.
- **Bang-bang structure.** The time-optimal profile alternates between maximum
  acceleration and maximum deceleration. It touches the MVC only at
  **switch points**.
- **Singularities.** At some points on the MVC, the bounds on $u$ become
  degenerate (for example, $a_i(s) = 0$ for a constraint $i$). Naive numerical
  integration oscillates or fails near these **dynamic singularities**.

### 1.5 Problem variants

The basic problem has many variants. Each variant changes which methods apply:

| Variant | What changes | Effect on difficulty |
| --- | --- | --- |
| Kinematic limits only | Velocity and acceleration bounds per joint | Easiest; closed-form steps possible |
| Torque limits | Bounds on $\tau(s)$ through the dynamics | Still linear in $(u, x)$ |
| Jerk limits | Bounds on $\dddot q$, which involve $du/ds$ | Non-convex in $(u, x)$; much harder |
| Torque-rate limits | Bounds on $\dot\tau$ | Non-convex, similar to jerk |
| Non-zero boundary velocity | $\dot s_0 \ne 0$ or $\dot s_1 \ne 0$ | Needed for replanning and blending |
| Cartesian limits | Tool speed, acceleration in task space | Usually still linear in $(u, x)$ |
| Contact and friction | Friction cones, ZMP, multi-contact | Linear after polyhedral approximation |
| Online / real-time | Must finish within a control period | Restricts the choice of algorithm |
| Non-time objectives | Energy, smoothness, or time-energy trade-off | Becomes a general optimal control problem |

### 1.6 Neighboring problems

Three neighboring problems share vocabulary with time parameterization. Keep
them apart:

- **Path parameterization.** The geometric path is fixed. Only $s(t)$ is
  chosen. This document focuses on this problem.
- **Waypoint interpolation.** The input is a list of waypoints, and the
  method may change the curve between them (for example, by blending corners).
  TOTG and the iterative methods in MoveIt belong here.
- **Point-to-point trajectory generation.** The input is a start state and a
  target state, with no path in between. Reflexxes and Ruckig solve this
  problem.

## 2. Methods

The literature contains five main families:

1. Numerical integration in the phase plane.
2. Dynamic programming.
3. Convex optimization.
4. Reachability analysis (TOPP-RA).
5. Kinematic and heuristic methods for waypoint paths.

A sixth topic, jerk-limited parameterization, cuts across the families and gets
its own section.

### 2.1 Numerical integration (NI)

**Idea.** Integrate the phase-plane dynamics with maximum acceleration
forward from the start and maximum deceleration backward from the goal. Find
switch points on the MVC, and integrate forward and backward from each one.
The optimal profile is the lower envelope of these curves.

**Key papers:**

- Bobrow, Dubowsky, and Gibson, "Time-optimal control of robotic manipulators
  along specified paths", IJRR, 1985.
- Shin and McKay, "Minimum-time control of robotic manipulators with geometric
  path constraints", IEEE TAC, 1985.
- Pfeiffer and Johanni, "A concept for manipulator trajectory planning", IEEE
  J. Robotics and Automation, 1987. Shows that points where the limit curve
  is not differentiable can be switch points, and gives a necessary condition
  for them.
- Slotine and Yang, "Improving the efficiency of time-optimal path-following
  algorithms", IEEE TRA, 1989. Classifies the cases of switch points in more
  detail.
- Shiller and Lu, "Computation of path constrained time optimal motions with
  dynamic singularities", ASME J. Dyn. Sys., 1992. Handles singular points and
  singular arcs.
- Pham, "A general, fast, and robust implementation of the time-optimal path
  parameterization algorithm", IEEE T-RO, 2014. Gives a complete treatment of
  dynamic singularities and ships as the
  [`TOPP`](https://github.com/quangounet/TOPP) library. The library is no
  longer actively maintained, and its README recommends TOPP-RA instead.

**Strengths:**

- Very fast. The cost is roughly linear in the number of grid points.
- Gives the exact bang-bang optimum when it succeeds.

**Weaknesses:**

- Hard to implement correctly. Switch point detection and singularities need
  careful special-case code.
- Fragile in practice. Small numerical errors can make the integration fail.
- Supports only constraints linear in $(u, x)$. Jerk limits do not fit.

### 2.2 Dynamic programming (DP)

**Idea.** Discretize the phase plane into a grid over $(s, \dot s)$. Search for
the minimum-time path through the grid with dynamic programming.

**Key papers:**

- Shin and McKay, "A dynamic programming approach to trajectory planning of
  robotic manipulators", IEEE TAC, 1986.

**Strengths:** Simple, and accepts general cost functions and constraints.

**Weaknesses:** The grid over $\dot s$ makes the method slow and memory hungry.
The resolution limits the accuracy. DP is mostly of historical interest for
TOPP today.

### 2.3 Convex optimization

**Idea.** Use the change of variables $x = \dot s^2$, $u = \ddot s$ from
Section 1.3. Discretize $s$ into $N$ points. The time objective becomes a sum
of convex terms in $x$, and every constraint is linear. Solve the result as a
second-order cone program (SOCP) or a linear program.

**Key papers:**

- Verscheure, Demeulenaere, Swevers, De Schutter, and Diehl, "Time-optimal path
  tracking for robots: A convex optimization approach", IEEE TAC, 2009. The
  foundational paper of this family.
- Debrouwere, Van Loock, Pipeleers, Tran Dinh, Diehl, De Schutter, and Swevers,
  "Time-optimal path following for robots with convex-concave constraints using
  sequential convex programming", IEEE T-RO, 2013. Handles velocity-dependent
  torque, torque-rate, and joint or Cartesian jerk constraints. The method
  writes each non-convex constraint as a difference of convex functions and
  solves the problem by sequential convex programming (SCP).
- Lipp and Boyd, "Minimum-time speed optimisation over a fixed path", Int. J.
  Control, 2014. Accepts general convex constraint sets, while the objective
  stays minimum time. Solves the problem with a log-barrier interior-point
  method that exploits the problem structure for real-time use.
- Hauser, "Fast interpolation and time-optimization with contact", IJRR, 2014.
  Uses sequential linear programming and supports velocity, acceleration,
  torque, and polyhedral friction constraints at many contact points.

**Strengths:**

- Robust. Off-the-shelf solvers return a solution or prove infeasibility.
- Flexible. Any additional convex constraint, such as a Cartesian speed limit,
  keeps the problem convex.

**Weaknesses:**

- Slower than NI, because one large optimization covers the whole path. Pham
  and Pham (2018) estimate $O(KmN^3)$ for a sequential linear programming
  solver with $K$ iterations, compared with $O(m^2 N)$ for NI.
- The discretization makes the result slightly suboptimal and only enforces
  constraints at grid points.

### 2.4 Reachability analysis (TOPP-RA)

**Idea.** Combine the speed of NI with the robustness of convex optimization.
Discretize $s$ into $N$ stages and treat the problem as a discrete-time control
problem with state $x_i$ and control $u_i$:

1. **Backward pass.** Starting from the goal, compute the *controllable set*
   $K_i$ at each stage: the interval of $x_i$ values from which the goal remains
   reachable. Each step solves two small linear programs.
2. **Forward pass.** Starting from the start, choose at each stage the largest
   $u_i$ that keeps $x_{i+1}$ inside $K_{i+1}$. Each step solves one linear
   program, so the algorithm solves $3N$ linear programs in total. Each program
   has only two variables.

**Key papers:**

- Pham and Pham, "A new approach to time-optimal path parameterization based on
  reachability analysis", IEEE T-RO, 34(3):645-659, 2018.
  [arXiv:1707.07239](https://arxiv.org/abs/1707.07239)
- Pham and Pham, "Time-optimal path tracking via reachability analysis", 2017.
  [arXiv:1709.05101](https://arxiv.org/abs/1709.05101)

**Strengths:**

- Runs in $O(mN)$ for $m$ constraints and $N$ grid points, compared with
  $O(m^2 N)$ for NI. In the authors' experiments, TOPP-RA runs about as fast as
  NI for few constraints and faster from $m \ge 22$.
- Succeeds as reliably as convex optimization (100% success rate in the
  authors' experiments).
- Needs no switch point search and has no trouble with dynamic singularities.
- Returns the set of admissible velocities (admissible velocity propagation),
  which helps kinodynamic planners.
- Supports robust variants under parametric uncertainty.

**Weaknesses:**

- Discretization makes the result approximately optimal, as with convex
  optimization.
- The greedy forward pass is optimal even for the discretized problem only
  under a condition on the step size. Theorem 2 of the paper proves optimality
  for small steps when the path has no zero-inertia points, where some
  $\partial q_j/\partial s$ crosses zero. Theorem 3 bounds the extra time by
  $O(\Delta)$ when the path has them. The [Lean proofs](../README.md#lean-proofs)
  in this repository formalize the condition and give a two-stage instance
  where the greedy pass is not optimal.
- Does not support jerk limits directly.

**Implementations:**

- [`toppra`](https://github.com/hungpham2511/toppra): Python and C++ library by
  the authors. The README plans to replace the pure Python implementation with
  the C++ implementation and its Python bindings.
- [Drake](https://drake.mit.edu/doxygen_cxx/classdrake_1_1multibody_1_1_toppra.html):
  `drake::multibody::Toppra`.
- [MATLAB Robotics System Toolbox](https://www.mathworks.com/help/robotics/ug/generate-time-optimal-trajectories-with-velocity-and-acceleration-limits-using-toppra-solver.html):
  `contopptraj`.

### 2.5 Kinematic and heuristic methods for waypoint paths

Motion planners usually return a piecewise linear path through waypoints. A
piecewise linear path has corners, so a time-optimal trajectory along it must
stop at every corner. The methods in this section handle that issue in
different ways.

#### Trapezoidal and parabolic blends

- **Linear segments with parabolic blends (LSPB).** Each joint follows a
  trapezoidal velocity profile. Blends at waypoints round the corners. This is
  the textbook method found in most industrial controllers.
- **Parabolic ramps.** Hauser and Ng-Thow-Hing, "Fast smoothing of manipulator
  trajectories using optimal bounded-acceleration shortcuts", ICRA, 2010. The
  method computes closed-form time-optimal segments under velocity and
  acceleration bounds. It repeatedly picks two random points on the trajectory
  and replaces the part between them with such a segment when the segment is
  collision-free.

#### Iterative heuristics in ROS / MoveIt

- **Iterative Parabolic Time Parameterization (IPTP).** The method first sets
  each segment to the shortest duration that the velocity limits allow. It then
  lengthens segments step by step (by 1% per step, up to 100 iterations) until
  the finite-difference acceleration at each waypoint is within the limits. The
  method checks limits only at waypoints, and the result is not time-optimal.
- **Iterative Spline Parameterization (ISP).** Ken Anderson wrote this method
  in 2017. It fits a clamped cubic spline through the waypoints and, by
  default, adds two extra points so that the spline can match the boundary
  velocity and acceleration. It then stretches segment durations iteratively
  until the accelerations are within the limits. Position, velocity, and
  acceleration are continuous, but jerk is not. The code claims support for
  non-zero boundary velocity and acceleration, but a test in
  [moveit2#1780](https://github.com/moveit/moveit2/pull/1780) showed that ISP
  returned a wrong final state without reporting an error.

[moveit2#1780](https://github.com/moveit/moveit2/pull/1780), merged in
December 2022, removed both methods from MoveIt 2 in favor of TOTG. The
removal applies to the `main` branch (Iron and later). The Humble branch and
MoveIt 1 still ship both methods.

#### Time-Optimal Trajectory Generation (TOTG)

- Kunz and Stilman, "Time-optimal trajectory generation for path following
  with bounded acceleration and velocity", RSS, 2012.
- The method replaces each corner of the piecewise linear path with a circular
  arc that stays within a distance $\delta$ of the waypoint. The result is a
  differentiable path. The method then integrates in the phase plane under
  joint velocity and acceleration limits: forward with maximum acceleration,
  backward with maximum deceleration, and through switch points on the limit
  curve.
- TOTG is the default time parameterization in
  [MoveIt 2](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html).
  The robot must start and end at rest.

### 2.6 Jerk-limited parameterization

Joint acceleration limits alone allow instantaneous jumps in acceleration. Such
jumps excite vibrations in real hardware. Jerk limits remove them, but the jerk
of the joint depends on $du/ds$:

$$
\dddot q = q'\,\dddot s + 3 q''\,\dot s\,\ddot s + q'''\,\dot s^3,
\qquad \dddot s = \sqrt{x}\,\frac{du}{ds}.
$$

The constraint is non-convex in $(u, x)$, so the methods in Sections 2.1 to 2.4
do not apply directly. Approaches include:

- **Sequential convex programming.** Debrouwere et al. (2013) write the jerk
  constraint as a difference of convex functions, linearize the concave part,
  and iterate.
- **Iterated sequential linear programming.** Lee, Bylard, Sun, and Sentis,
  "On the performance of jerk-constrained time-optimal trajectory planning for
  industrial manipulators", ICRA, 2024
  ([arXiv:2404.07889](https://arxiv.org/abs/2404.07889)). The method uses
  convexity to write conservative jerk inequalities and solves the non-convex
  problem as an iterated sequential linear program.
- **Jerk-limited traversal of one-dimensional paths.** Kiemel and Kroger,
  "Jerk-limited traversal of one-dimensional paths and its application to
  multi-dimensional path tracking", ICRA, 2024
  ([arXiv:2407.13423](https://arxiv.org/abs/2407.13423)). For each path
  dimension, a binary search finds the feasible range of target accelerations
  at each waypoint. An iterative scheme then adjusts the progress along the
  reference path to track a multi-dimensional path approximately.
- **Post-processing.** Run TOPP or TOTG first, then smooth the result with a
  jerk-limited generator. MoveIt 2 offers Ruckig as an optional response
  adapter (`AddRuckigTrajectorySmoothing`). The adapter must run after a time
  parameterization such as TOTG, and it is not in the default pipeline.

### 2.7 Online trajectory generation (related)

Online trajectory generation (OTG) computes a time-optimal motion from the
current state to a target state within one control cycle. OTG does not follow a
given path, but it is often combined with time parameterization:

- Kroger and Wahl, "Online trajectory generation: Basic concepts for
  instantaneous reactions to unforeseen events", IEEE T-RO, 2010. Basis of the
  Reflexxes library.
- Berscheid and Kroger, "Jerk-limited real-time trajectory generation with
  arbitrary target states", RSS, 2021.
  [arXiv:2105.04830](https://arxiv.org/abs/2105.04830). Basis of the
  [Ruckig](https://github.com/pantor/ruckig) library. Supports velocity,
  acceleration, and jerk limits with time synchronization across joints. The
  open-source Community Version handles intermediate waypoints only through a
  cloud API. Local waypoint support requires the commercial Ruckig Pro.

## 3. Comparison

The following table summarizes the methods:

| Method | Constraints | Optimality | Speed | Robustness | Boundary velocity | Typical use |
| --- | --- | --- | --- | --- | --- | --- |
| NI (Bobrow, Pham 2014) | Linear in $(u, x)$ incl. torque | Exact | Very fast | Fragile near singularities | Yes | Dynamic TOPP when well implemented |
| DP (Shin & McKay 1986) | General | Grid-limited | Slow | Robust | Yes | Historical, general costs |
| Convex opt. (Verscheure 2009) | Convex, incl. torque | Near-optimal (grid) | Slow to moderate | Very robust | Yes | Offline, custom objectives |
| TOPP-RA (Pham 2018) | Linear in $(u, x)$ incl. torque | Near-optimal (grid) | Very fast | Robust | Yes | General-purpose TOPP |
| TOTG (Kunz 2012) | Joint vel. and acc. | Optimal on blended path | Fast | Robust | No (rest to rest) | MoveIt default |
| IPTP / ISP | Joint vel. and acc. | Not optimal | Fast | Robust | ISP: claimed, buggy | MoveIt 1, MoveIt 2 Humble |
| SCP for jerk (Debrouwere 2013) | Convex-concave incl. jerk | Local optimum | Slow | Moderate | Yes | Offline smooth motion |
| Ruckig (Berscheid 2021) | Vel., acc., jerk | Optimal point to point | Real-time | Robust | Yes | Online, post-smoothing |

## 4. Choosing a method

Use the following rules of thumb:

- For a planner output in ROS, start with TOTG, and add the optional Ruckig
  smoothing adapter when you need jerk limits.
- For torque, Cartesian, or contact constraints, use TOPP-RA.
- For custom convex constraints, use convex optimization. For non-convex
  constraints such as torque rate, use sequential convex programming.
- For reactive control with a moving target, use online trajectory generation
  such as Ruckig.
- For jerk-limited time-optimal path following, expect an iterative or
  sequential method. No single method dominates yet.

## 5. Open-source implementations

| Library | Methods | Language |
| --- | --- | --- |
| [toppra](https://github.com/hungpham2511/toppra) | TOPP-RA | Python, C++ |
| [TOPP](https://github.com/quangounet/TOPP) | NI (Pham 2014), unmaintained | C++, Python |
| [Drake](https://drake.mit.edu/) | TOPP-RA | C++, Python |
| [MoveIt 2](https://moveit.picknik.ai/) | TOTG, optional Ruckig smoothing | C++ |
| [Ruckig](https://github.com/pantor/ruckig) | Jerk-limited OTG | C++, Python |
| [MATLAB Robotics System Toolbox](https://www.mathworks.com/help/robotics/) | TOPP-RA (`contopptraj`) | MATLAB |

## References

1. K. Kant and S. W. Zucker, "Toward efficient trajectory planning: The
   path-velocity decomposition", IJRR, 5(3):72-89, 1986.
   doi:10.1177/027836498600500304
2. J. E. Bobrow, S. Dubowsky, and J. S. Gibson, "Time-optimal control of
   robotic manipulators along specified paths", IJRR, 4(3):3-17, 1985.
   doi:10.1177/027836498500400301
3. K. G. Shin and N. D. McKay, "Minimum-time control of robotic manipulators
   with geometric path constraints", IEEE TAC, AC-30(6):531-541, 1985.
   doi:10.1109/TAC.1985.1104009
4. K. G. Shin and N. D. McKay, "A dynamic programming approach to trajectory
   planning of robotic manipulators", IEEE TAC, AC-31(6):491-500, 1986.
   doi:10.1109/TAC.1986.1104317
5. F. Pfeiffer and R. Johanni, "A concept for manipulator trajectory planning",
   IEEE J. Robotics and Automation, 3(2):115-123, 1987.
   doi:10.1109/JRA.1987.1087090
6. J.-J. E. Slotine and H. S. Yang, "Improving the efficiency of time-optimal
   path-following algorithms", IEEE TRA, 5(1):118-124, 1989.
   doi:10.1109/70.88024
7. Z. Shiller and H.-H. Lu, "Computation of path constrained time optimal
   motions with dynamic singularities", ASME J. Dyn. Sys. Meas. Control,
   114(1):34-40, 1992. doi:10.1115/1.2896505
8. D. Verscheure, B. Demeulenaere, J. Swevers, J. De Schutter, and M. Diehl,
   "Time-optimal path tracking for robots: A convex optimization approach",
   IEEE TAC, 54(10):2318-2327, 2009. doi:10.1109/TAC.2009.2028959
9. K. Hauser and V. Ng-Thow-Hing, "Fast smoothing of manipulator trajectories
   using optimal bounded-acceleration shortcuts", ICRA, pp. 2493-2498, 2010.
10. T. Kroger and F. M. Wahl, "Online trajectory generation: Basic concepts for
    instantaneous reactions to unforeseen events", IEEE T-RO, 26(1):94-111,
    2010.
11. T. Kunz and M. Stilman, "Time-optimal trajectory generation for path
    following with bounded acceleration and velocity", RSS, 2012.
    [PDF](https://www.roboticsproceedings.org/rss08/p27.pdf)
12. F. Debrouwere, W. Van Loock, G. Pipeleers, Q. Tran Dinh, M. Diehl,
    J. De Schutter, and J. Swevers, "Time-optimal path following for robots
    with convex-concave constraints using sequential convex programming", IEEE
    T-RO, 29(6):1485-1495, 2013. doi:10.1109/TRO.2013.2277565
13. Q.-C. Pham, "A general, fast, and robust implementation of the
    time-optimal path parameterization algorithm", IEEE T-RO, 30(6):1533-1540,
    2014. doi:10.1109/TRO.2014.2351113,
    [arXiv:1312.6533](https://arxiv.org/abs/1312.6533)
14. T. Lipp and S. Boyd, "Minimum-time speed optimisation over a fixed path",
    Int. J. Control, 87(6):1297-1311, 2014. doi:10.1080/00207179.2013.875224
15. K. Hauser, "Fast interpolation and time-optimization with contact", IJRR,
    33(9):1231-1250, 2014. doi:10.1177/0278364914527855
16. H. Pham and Q.-C. Pham, "A new approach to time-optimal path
    parameterization based on reachability analysis", IEEE T-RO,
    34(3):645-659, 2018. doi:10.1109/TRO.2018.2819195,
    [arXiv:1707.07239](https://arxiv.org/abs/1707.07239)
17. L. Berscheid and T. Kroger, "Jerk-limited real-time trajectory generation
    with arbitrary target states", RSS, 2021.
    [arXiv:2105.04830](https://arxiv.org/abs/2105.04830)
18. J. Lee, A. Bylard, R. Sun, and L. Sentis, "On the performance of
    jerk-constrained time-optimal trajectory planning for industrial
    manipulators", ICRA, 2024. doi:10.1109/ICRA57147.2024.10610437,
    [arXiv:2404.07889](https://arxiv.org/abs/2404.07889)
19. J. C. Kiemel and T. Kroger, "Jerk-limited traversal of one-dimensional
    paths and its application to multi-dimensional path tracking", ICRA, 2024.
    [arXiv:2407.13423](https://arxiv.org/abs/2407.13423)
