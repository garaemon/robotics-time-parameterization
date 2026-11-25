# robotics-time-parameterization

This repository explains the time parameterization problem for robot motion:
how to turn a geometric path into a trajectory that respects velocity,
acceleration, jerk, and torque limits.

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
