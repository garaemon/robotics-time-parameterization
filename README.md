# robotics-time-parameterization

This repository explains the time parameterization problem for robot motion:
how to turn a geometric path into a trajectory that respects velocity,
acceleration, jerk, and torque limits.

It has three parts:

- [A survey of the problem and the methods](docs/survey.md).
- `timeparam`, a Python library that runs the main algorithms behind one API
  and plots their results side by side.
- [Lean 4 proofs](#lean-proofs) of claims that the methods rely on.

## The `timeparam` library

### Algorithms

Every algorithm takes a `Problem` and returns a `ParameterizationResult`:

| Class | Algorithm | Kind | Source |
| --- | --- | --- | --- |
| `ReachabilityAnalysis` | TOPP-RA (Pham and Pham, 2018) | Path, time-optimal | Reimplementation |
| `ConvexOptimization` | SOCP of Verscheure et al. (2009) | Path, time-optimal | Reimplementation on CVXPY |
| `NumericalIntegration` | Phase-plane integration (Bobrow et al., 1985) | Path, time-optimal | Educational reimplementation |
| `ToppraLibrary` | TOPP-RA | Path, time-optimal | Wraps [`toppra`](https://github.com/hungpham2511/toppra) |
| `TimeOptimalTrajectoryGeneration` | TOTG (Kunz and Stilman, 2012) | Waypoints, time-optimal on a blended path | Reimplementation |
| `IterativeParabolicTimeParameterization` | IPTP from MoveIt | Waypoints, heuristic | Port of the MoveIt 2 Humble C++ code |
| `IterativeSplineParameterization` | ISP from MoveIt | Waypoints, heuristic | Port of the MoveIt 2 Humble C++ code |
| `RuckigWaypoints` | Jerk-limited, stop at each waypoint | Waypoints, jerk-limited | Wraps [`ruckig`](https://github.com/pantor/ruckig) |
| `JerkLimitedWaypoints` | Ruckig-style S-curves, stop at each waypoint or pass through it (`pass_through=True`) | Waypoints, jerk-limited | Self-contained, no external library |
| `QuinticTimeScaling` | Minimum-jerk quintic time scaling (Flash and Hogan, 1985) | Path, fixed shape | Textbook baseline, bounds jerk too |
| `TrapezoidalTimeScaling` | Trapezoidal velocity time scaling (LSPB) | Path, fixed shape | Textbook baseline |

The two fixed-shape baselines follow the same spline as TOPP-RA with
`s(t) = L sigma(t / T)` for a fixed `sigma`, and choose only `T`. They show
how much time TOPP gains by shaping `s(t)` instead of stretching one shape.

### Starting from a moving state

`Problem` takes an optional `initial_velocity` and `initial_acceleration`.
The algorithms treat them as follows:

- TOPP-RA, the convex program, and NI follow a spline that leaves along
  the initial velocity. They start at the matching path speed, clipped to
  the controllable set.
- ISP clamps its spline to the initial velocity, as MoveIt does.
- `RuckigWaypoints` and `JerkLimitedWaypoints` start from the full state.
- TOTG, IPTP, and the fixed-shape baselines assume a rest start and
  ignore both.

`JerkLimitedWaypoints` exists so that the web demo can run a jerk-limited
planner in the browser. With `pass_through=True`, it crosses each inner
waypoint at TOPP-RA's velocity there instead of stopping. TOPP-RA ignores
jerk, so a waypoint whose velocity the jerk limit cannot reach in time gets
a fraction of it, or a stop. From rest, it matches ruckig's duration. From a
moving state, it can be up to a few percent slower, because its profile
family misses some of ruckig's shapes.

The path-based algorithms share one discretized phase plane
(`timeparam.phase_plane`). Their constraints hold at both ends of each grid
interval, as in toppra's interpolation scheme. On the example problem,
TOPP-RA, the convex program, and the `toppra` library return the same
duration to four digits.

### Quick start

```python
import numpy as np

from timeparam import (
    KinematicLimits,
    Problem,
    ReachabilityAnalysis,
    compute_limit_usage,
)

problem = Problem(
    waypoints=np.array([[0.0, 0.0], [1.0, 0.5], [1.5, 1.5]]),
    limits=KinematicLimits(
        velocity=np.array([1.0, 1.0]), acceleration=np.array([2.0, 2.0])
    ),
)
result = ReachabilityAnalysis().parameterize(problem)
samples = result.trajectory.sample(np.linspace(0.0, result.trajectory.duration, 100))
print(
    result.trajectory.duration, compute_limit_usage(result.trajectory, problem.limits)
)
```

### Comparing every algorithm

The example script runs all algorithms on one 3-joint problem, prints a
summary, and writes the figures below:

```bash
uv run python examples/compare_algorithms.py --output-dir docs/images
```

| algorithm | duration | compute | peak vel / limit | peak acc / limit |
| --- | --- | --- | --- | --- |
| TOPP-RA | 4.301 s | 42 ms | 1.000 | 1.000 |
| Convex optimization | 4.301 s | 88 ms | 1.000 | 1.000 |
| Numerical integration | 4.302 s | 42 ms | 1.000 | 1.000 |
| toppra (library) | 4.301 s | 16 ms | 1.000 | 1.000 |
| TOTG | 4.212 s | 42 ms | 1.000 | 1.000 |
| IPTP | 4.364 s | 6 ms | 1.031 | 2.505 |
| ISP | 4.529 s | 27 ms | 1.000 | 1.000 |
| Ruckig | 5.733 s | 1 ms | 1.000 | 1.000 |

Computation times come from one run on a desktop CPU and vary by machine.

Things to notice:

- TOTG is faster than TOPP-RA because its blended path cuts the corners
  instead of following the spline.
- IPTP checks accelerations only at waypoints. The quintic interpolation
  that a ROS controller applies overshoots the acceleration limit by 2.5x.
- Ruckig is the only method that limits jerk. Without a local waypoint API,
  it stops at every waypoint and takes the longest.

![Joint-space paths](docs/images/joint_space_paths.png)
![Phase plane](docs/images/phase_plane.png)
![Joint profiles](docs/images/joint_profiles.png)
![Timing summary](docs/images/timing_summary.png)

## Web demo

Try it at <https://garaemon.github.io/robotics-time-parameterization/>.

`web/` holds an interactive page with TypeScript ports of the
self-implemented algorithms. The page shows a 6-axis arm or a dual-arm
humanoid that traces a figure-eight hand target found by IK. You can move
the target while the robot moves. Each algorithm then replans from its own
state, and the page shows how each one responds.

![Web demo, replanning while moving](docs/images/web_demo_moving.png)

The page offers the following:

- **Scenarios:** start from rest, or replan while moving. In the moving
  scenario, TOTG, IPTP, and the fixed-shape baselines restart from rest, so
  their velocity jumps. The other algorithms keep the velocity they had.
- **Views:** all robots overlaid in one viewer, or one tile per algorithm.
- **Charts:** velocity, acceleration, and jerk of one joint against its
  limits, the phase plane, and summary bars.
- **Playground:** a two-joint robot drawn in joint space. Drag, add, or
  remove waypoints and change the per-joint velocity, acceleration, and
  jerk limits. Every algorithm replans as you drag, and dots every 0.25 s
  along each curve show where it moves fast or slow.
- **Algorithm pages:** `algorithm.html` explains each algorithm on its own
  page, with the derivation, the exact steps the demo runs, and a live
  two-joint figure against TOPP-RA. The overview page states the setup
  that every figure shares.
  The page text lives in Markdown files under `web/src/docs/`, with TeX
  between dollar signs.

Run it locally:

```bash
cd web
npm ci
npm run dev
```

`npm run build` writes two self-contained pages, `web/dist/index.html` and
`web/dist/algorithm.html`.
Every push to `main` builds these files and publishes them to the `gh-pages`
branch, which GitHub Pages serves.

The TypeScript port must reproduce the Python library. A golden test
compares durations and sampled states with
`web/test/fixtures/golden.json`, and the two agree to about 1e-13. The
browser has no SOCP solver, so the convex program uses a log-barrier
method instead of Clarabel, and agrees to about 1e-6. A pytest fails when
the fixture no longer matches the library. Regenerate it with:

```bash
uv run python -m timeparam.golden web/test/fixtures/golden.json
```

![Web demo, dual-arm tiles](docs/images/web_demo_dual_arm_tiles.png)

## Lean proofs

The `lean/` directory proves claims behind the methods with Lean 4 and
Mathlib. The proofs work over the real numbers. They verify the mathematics,
not the Python code or its floating-point arithmetic.

Every algorithm in the library has its core claims proved. Each row names the
file under `lean/TimeParam/` and, where one exists, the test that ties the
proof to the Python code.

| Algorithm | Proved claims | Lean file | Test |
| --- | --- | --- | --- |
| All path-based methods | At constant path acceleration, an interval of length `Δ` takes `2Δ / (v₀ + v₁)` seconds. | `IntervalTime.lean` | |
| TOPP-RA (`ReachabilityAnalysis`, `ToppraLibrary`) | Convex admissible sets give interval controllable sets. A parameterization exists exactly when the start is controllable. The greedy forward pass is time-optimal when larger states never have smaller best successors. | `Reachability.lean` | |
| | For polytopic stages, that condition holds when every constraint `a u + b x ≤ c` with `a > 0` satisfies `2Δb ≤ a`. | `PolytopeStages.lean` | |
| | Without the condition, the greedy pass can lose: a two-stage instance takes `75/56` instead of the greedy `3/2`. | `GreedyCounterexample.lean` | `test_greedy_pass_should_never_beat_convex_program` |
| | Error propagation of the greedy pass: when monotonicity fails by at most `ε_j` and errors grow by at most `c_j ≤ 1 + KΔ` per stage, the greedy pass loses at most `4 L exp(KL) ∑ε / m³` of travel time. | `GreedyStability.lean` | `test_greedy_loss_should_shrink_with_step` |
| Convex optimization | The travel time is convex in the squared path speeds. The second-order cone relaxation `c² ≤ x` has the same optimum. | `Convexity.lean` | |
| Numerical integration | The lower envelope of the curves integrated forward and backward from every MVC point is feasible and dominates every feasible profile, so it is time-optimal. With state-dependent bounds this needs the fastest successor to be monotone in the state, as TOPP-RA's greedy pass does. | `NumericalIntegration.lean` | |
| | Moving `D` from rest to rest with `\|ẍ\| ≤ A` takes at least `2 √(D / A)`. | `BangBang.lean` | `tests/test_bang_bang.py` |
| TOTG | The circular blend starts and ends on its circle, tangent to both segments. Its distance to the corner is `ℓ (1 - cos θ) / sin θ`, so MoveIt's blend distance keeps the path within `max_deviation`. | `TotgBlend.lean` | `tests/test_blend_geometry.py` |
| IPTP | Velocity-limited durations keep every segment velocity within its limit. Stretching a segment by `1.01` always terminates. | `Iptp.lean` | |
| | The motion between waypoints is not bounded: a quintic segment with limits met at both ends reaches 1.44 times the acceleration limit inside. | `QuinticOvershoot.lean` | `tests/test_lean_counterexample.py` |
| ISP | Scaling time by `λ` divides velocities by `λ` and accelerations by `λ²`, so ISP's global factor brings every knot within its limits. A cubic segment's acceleration peaks at a knot, so the acceleration limit holds on the whole spline. | `TimeScaling.lean` | `tests/test_time_scaling.py` |
| | The clamped spline system has exactly one solution. | `SplineSystem.lean` | `tests/test_time_scaling.py` |
| | The stretching loop terminates when the waypoints stay within a bounded distance. | `IspTermination.lean` | |
| Ruckig | Moving `D` from rest to rest with zero end accelerations and `\|x⃛\| ≤ J` takes at least `(32 D / J)^{1/3}`. | `BangBang.lean` | `tests/test_bang_bang.py` |
| | With active limits, no motion beats the seven-phase profile: `D ≤ A T²/4 - A² T/(2J)` with `A` saturated, `D ≤ V (T - 2 √(V/J))` with `V` saturated, and `D ≤ V (T - V/A - A/J)` with both. Ruckig attains every bound. | `RestToRest.lean` | `tests/test_bang_bang.py` |
| | Synchronized joints take the longest of the shortest single-joint durations, because a slower motion stays within the limits. | `Synchronization.lean` | `tests/test_bang_bang.py` |
| | The seven-phase profile is a motion within the limits that covers `J τ (τ + τₐ)(2τ + τₐ + τᵥ)` in `4τ + 2τₐ + τᵥ`, so it attains the bounds above and is time-optimal. | `RuckigOptimality.lean` | |

The proofs have limits worth knowing:

- Ruckig is proved optimal for rest-to-rest motion, including the
  construction of its profile. Motions that start or end with nonzero
  velocity or acceleration are not covered.
- ISP's termination assumes that the waypoints stay within a bounded
  distance. ISP's default `add_points` option moves two waypoints in every
  iteration, and for some segment durations the moved points land far
  outside the original waypoints, so the assumption is not proved for it.
  A random search with hill climbing over 41,701 inputs found no input on
  which the loop runs forever: the slowest one stopped after 1,624
  iterations.
- TOPP-RA's Theorem 3, the `O(Δ)` loss near a zero-inertia point, is not
  proved. `GreedyStability.lean` bounds the loss through error propagation,
  but its gain condition `c_j ≤ 1 + KΔ` can fail next to a zero-inertia
  point: a constraint with a small positive `a` and a negative `b` gives the
  largest successor a slope of `1 + 2Δ|b|/a`. The paper instead keeps both
  profiles in a strip of width `O(Δ)` (its Lemmas 3 to 5), and those lemmas
  are not formalized. The test `test_greedy_loss_should_shrink_with_step`
  measures the loss on a problem with zero-inertia points.

The step condition of `PolytopeStages.lean` does not hold on the example
problem. It fails on 12 of 400 intervals, all next to the three zero-inertia
points where some joint's `∂q/∂s` crosses zero. The TOPP-RA paper bounds the
resulting loss by `O(Δ)`. On the example the greedy pass is `4e-5` s slower
than the convex program with 100 intervals and matches it with 400.

Build the proofs with [elan](https://github.com/leanprover/elan) installed:

```bash
cd lean
lake exe cache get
lake build
```

## Development

This project uses [uv](https://docs.astral.sh/uv/) and
[pre-commit](https://pre-commit.com). Install the dependencies, including the
optional `toppra` and `ruckig` packages, and the hooks once after cloning:

```bash
uv sync --dev
pre-commit install
```

Run the checks:

```bash
uv run ruff check .
uv run ruff format --check .
uv run pyright
uv run pytest
```
