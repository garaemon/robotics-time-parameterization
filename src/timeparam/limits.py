"""Joint limits shared by every time parameterization algorithm."""

from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray


def convert_to_positive_vector(values: ArrayLike, name: str) -> NDArray[np.float64]:
    """Returns `values` as a 1-D float array, or raises if any entry is not > 0."""
    vector = np.atleast_1d(np.asarray(values, dtype=np.float64))
    if vector.ndim != 1 or np.any(vector <= 0.0):
        raise ValueError(f"{name} must be a 1-D array of positive values")
    return vector


@dataclass(frozen=True)
class KinematicLimits:
    """Symmetric per-joint bounds: |qd| <= velocity, |qdd| <= acceleration.

    `jerk` bounds |qddd|. Only jerk-aware algorithms such as Ruckig read it.
    """

    velocity: NDArray[np.float64]
    acceleration: NDArray[np.float64]
    jerk: NDArray[np.float64] | None = None

    def __post_init__(self) -> None:
        # The dataclass is frozen, so normalization must bypass __setattr__.
        object.__setattr__(
            self, "velocity", convert_to_positive_vector(self.velocity, "velocity")
        )
        object.__setattr__(
            self,
            "acceleration",
            convert_to_positive_vector(self.acceleration, "acceleration"),
        )
        if self.jerk is not None:
            object.__setattr__(
                self, "jerk", convert_to_positive_vector(self.jerk, "jerk")
            )
        expected_shape = self.velocity.shape
        if self.acceleration.shape != expected_shape or (
            self.jerk is not None and self.jerk.shape != expected_shape
        ):
            raise ValueError("all limits must have one entry per joint")

    @property
    def dof(self) -> int:
        """Returns the number of joints."""
        return int(self.velocity.shape[0])
