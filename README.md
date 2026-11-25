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

## Lean proofs

The `lean/` directory proves claims behind the methods with Lean 4 and
Mathlib. The proofs work over the real numbers. They verify the mathematics,
not the Python code or its floating-point arithmetic.

| File | Claim |
| --- | --- |
| `IntervalTime.lean` | At constant path acceleration, an interval of length `Δ` takes `2Δ / (v₀ + v₁)` seconds. |
| `Convexity.lean` | The total travel time is convex in the squared path speeds, so the program of Verscheure et al. (2009) is convex. |
| `TotgBlend.lean` | TOTG's circular blend starts and ends on its circle tangent to both segments, and its distance to the corner is `ℓ (1 - cos θ) / sin θ`, so MoveIt's choice of the blend distance `ℓ` keeps the path within `max_deviation`. |
| `QuinticOvershoot.lean` | A quintic segment whose end states satisfy the velocity and acceleration limits can exceed the acceleration limit between them, as IPTP's output does. |
| `Reachability.lean` | TOPP-RA on the discretized problem: convex admissible sets give interval controllable sets, a parameterization exists exactly when the start is controllable, and the greedy forward pass is time-optimal when larger states never have smaller best successors. |
| `PolytopeStages.lean` | For polytopic stages, the greedy pass is optimal when every constraint `a u + b x ≤ c` with `a > 0` satisfies `2Δb ≤ a`. |
| `GreedyCounterexample.lean` | Without that condition, a two-stage instance has an admissible parameterization faster than the greedy one (`75/56` against `3/2`). |

Two tests tie the proofs to the Python code:

- `tests/test_lean_counterexample.py` checks that the library's quintic
  interpolation produces the same polynomial as the Lean counterexample.
- `tests/test_blend_geometry.py` checks that `build_corner_arc` ends tangent
  to the outgoing segment and passes the corner at the proved distance.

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
