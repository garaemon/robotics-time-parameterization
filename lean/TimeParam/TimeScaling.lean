module

public import Mathlib

/-!
# Uniform time scaling in ISP

The global adjustment of the iterative spline parameterization (ISP) in
MoveIt multiplies every segment duration by one factor
`λ = max(1, r_v, √r_a)`, where `r_v` and `r_a` are the largest ratios of knot
velocity and knot acceleration to their limits. `apply_global_adjustment` in
`src/timeparam/algorithms/isp.py` ports it.

This file proves the three facts it relies on:

* `hasDerivAt_timeScaled`: slowing a motion down by `λ` divides velocities by
  `λ` and accelerations by `λ²`.
* `scaled_knot_within_limits`: the chosen `λ` brings every knot within the
  velocity and acceleration limits.
* `abs_cubic_acceleration_le`: the acceleration of a cubic segment is
  affine in time, so it peaks at a knot. Acceleration limits at the knots
  therefore hold on the whole spline. Velocities have no such guarantee.
-/

@[expose] public section

namespace TimeParam

namespace TimeScaling

/-- Slowing the motion down by `λ` divides velocity by `λ` and acceleration
by `λ²`. -/
theorem hasDerivAt_timeScaled {q v a : ℝ → ℝ} {scale : ℝ}
    (h_position : ∀ t, HasDerivAt q (v t) t) (h_velocity : ∀ t, HasDerivAt v (a t) t)
    (t : ℝ) :
    HasDerivAt (fun τ => q (τ / scale)) (v (t / scale) / scale) t ∧
      HasDerivAt (fun τ => v (τ / scale) / scale) (a (t / scale) / scale ^ 2) t := by
  have h_inner : HasDerivAt (fun τ : ℝ => τ / scale) (1 / scale) t :=
    (hasDerivAt_id t).div_const scale
  exact ⟨((h_position (t / scale)).comp t h_inner).congr_deriv (by ring),
    (((h_velocity (t / scale)).comp t h_inner).div_const scale).congr_deriv (by ring)⟩

/-- The factor of the global adjustment brings a knot within its limits. -/
theorem scaled_knot_within_limits {velocity acceleration velocityLimit accelerationLimit
    velocityRatio accelerationRatio : ℝ}
    (h_velocity_limit : 0 < velocityLimit) (h_acceleration_limit : 0 < accelerationLimit)
    (h_velocity_ratio : |velocity| / velocityLimit ≤ velocityRatio)
    (h_acceleration_ratio : |acceleration| / accelerationLimit ≤ accelerationRatio) :
    let scale := max 1 (max velocityRatio (√accelerationRatio))
    |velocity / scale| ≤ velocityLimit ∧ |acceleration / scale ^ 2| ≤ accelerationLimit := by
  intro scale
  have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos (le_max_left _ _)
  have h_scale_velocity : velocityRatio ≤ scale :=
    (le_max_left _ _).trans (le_max_right _ _)
  have h_scale_acceleration : √accelerationRatio ≤ scale :=
    (le_max_right _ _).trans (le_max_right _ _)
  constructor
  · rw [abs_div, abs_of_pos h_scale_pos, div_le_iff₀ h_scale_pos]
    rw [div_le_iff₀ h_velocity_limit] at h_velocity_ratio
    nlinarith
  · have h_ratio_nonneg : 0 ≤ accelerationRatio :=
      (div_nonneg (abs_nonneg _) h_acceleration_limit.le).trans h_acceleration_ratio
    have h_square : accelerationRatio ≤ scale ^ 2 := by
      calc accelerationRatio = √accelerationRatio ^ 2 := (Real.sq_sqrt h_ratio_nonneg).symm
        _ ≤ scale ^ 2 := pow_le_pow_left₀ (Real.sqrt_nonneg _) h_scale_acceleration 2
    rw [abs_div, abs_of_pos (pow_pos h_scale_pos 2), div_le_iff₀ (pow_pos h_scale_pos 2)]
    rw [div_le_iff₀ h_acceleration_limit] at h_acceleration_ratio
    nlinarith [mul_le_mul_of_nonneg_left h_square h_acceleration_limit.le]

/-- On a cubic segment `c₀ + c₁ t + c₂ t² + c₃ t³` over `[0, h]`, the
acceleration `2 c₂ + 6 c₃ t` never exceeds its larger value at the knots. -/
theorem abs_cubic_acceleration_le {c₂ c₃ h t : ℝ} (h_time : t ∈ Set.Icc 0 h) :
    |2 * c₂ + 6 * c₃ * t| ≤ max |2 * c₂ + 6 * c₃ * 0| |2 * c₂ + 6 * c₃ * h| := by
  rcases h_time.1.eq_or_lt with h_start | h_inside
  · rw [← h_start]
    exact le_max_left _ _
  · have h_length : 0 < h := lt_of_lt_of_le h_inside h_time.2
    -- The acceleration at `t` mixes the knot values with weights `1 - t/h` and `t/h`.
    have h_mix : 2 * c₂ + 6 * c₃ * t =
        (1 - t / h) * (2 * c₂ + 6 * c₃ * 0) + t / h * (2 * c₂ + 6 * c₃ * h) := by
      field_simp
      ring
    have h_weight_nonneg : 0 ≤ t / h := div_nonneg h_time.1 h_length.le
    have h_weight_le_one : t / h ≤ 1 := (div_le_one h_length).mpr h_time.2
    rw [h_mix]
    calc |(1 - t / h) * (2 * c₂ + 6 * c₃ * 0) + t / h * (2 * c₂ + 6 * c₃ * h)|
        ≤ |(1 - t / h) * (2 * c₂ + 6 * c₃ * 0)| + |t / h * (2 * c₂ + 6 * c₃ * h)| :=
          abs_add_le _ _
      _ = (1 - t / h) * |2 * c₂ + 6 * c₃ * 0| + t / h * |2 * c₂ + 6 * c₃ * h| := by
          rw [abs_mul, abs_mul, abs_of_nonneg (by linarith), abs_of_nonneg h_weight_nonneg]
      _ ≤ (1 - t / h) * max |2 * c₂ + 6 * c₃ * 0| |2 * c₂ + 6 * c₃ * h| +
            t / h * max |2 * c₂ + 6 * c₃ * 0| |2 * c₂ + 6 * c₃ * h| := by
          exact add_le_add (mul_le_mul_of_nonneg_left (le_max_left _ _) (by linarith))
            (mul_le_mul_of_nonneg_left (le_max_right _ _) h_weight_nonneg)
      _ = max |2 * c₂ + 6 * c₃ * 0| |2 * c₂ + 6 * c₃ * h| := by ring

end TimeScaling

end TimeParam

end
