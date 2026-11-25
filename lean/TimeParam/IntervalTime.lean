module

public import Mathlib

/-!
# Travel time of one grid interval

Path-based methods hold the path acceleration `u` constant on each grid
interval of length `Δ`. The path speed then goes from `v₀` to `v₁` with
`v₁² = v₀² + 2 u Δ`, and the interval takes `2 Δ / (v₀ + v₁)` seconds.

The Python library relies on this formula in two places:

* `compute_knot_times` in `src/timeparam/trajectory.py`.
* The objective of `src/timeparam/algorithms/convex.py`.
-/

@[expose] public section

namespace TimeParam

/-- Path position `t` seconds after leaving with speed `v₀` at constant path
acceleration `u`. -/
noncomputable def pathPosition (v₀ u t : ℝ) : ℝ := v₀ * t + u * t ^ 2 / 2

/-- The path speed is the time derivative of `pathPosition`. -/
theorem hasDerivAt_pathPosition (v₀ u t : ℝ) :
    HasDerivAt (pathPosition v₀ u) (v₀ + u * t) t := by
  have h_derivative :=
    ((hasDerivAt_id t).const_mul v₀).add (((hasDerivAt_pow 2 t).const_mul u).div_const 2)
  convert h_derivative using 1
  · funext s
    simp [pathPosition]
  · simp
    ring

/-- Any motion at constant path acceleration that covers `Δ` and ends at
speed `v₁` takes `2 Δ / (v₀ + v₁)` seconds. -/
theorem interval_time_eq {v₀ v₁ u t Δ : ℝ}
    (h_speed : v₁ = v₀ + u * t) (h_distance : pathPosition v₀ u t = Δ)
    (h_speed_sum : 0 < v₀ + v₁) :
    t = 2 * Δ / (v₀ + v₁) := by
  rw [eq_div_iff h_speed_sum.ne', ← h_distance, h_speed, pathPosition]
  ring

/-- Conversely, speeds that satisfy `v₁² = v₀² + 2 u Δ` are reached after
`2 Δ / (v₀ + v₁)` seconds, at the end of the interval. -/
theorem interval_time_reaches_end {v₀ v₁ u Δ : ℝ}
    (h_squared_speed : v₁ ^ 2 = v₀ ^ 2 + 2 * u * Δ)
    (h_speed_sum : 0 < v₀ + v₁) :
    v₁ = v₀ + u * (2 * Δ / (v₀ + v₁)) ∧
      pathPosition v₀ u (2 * Δ / (v₀ + v₁)) = Δ := by
  have h_speed_change : v₁ - v₀ = 2 * u * Δ / (v₀ + v₁) := by
    rw [eq_div_iff h_speed_sum.ne']
    linear_combination h_squared_speed
  constructor
  · have h_speed_gain : u * (2 * Δ / (v₀ + v₁)) = 2 * u * Δ / (v₀ + v₁) := by ring
    linarith
  · unfold pathPosition
    field_simp
    linear_combination (-Δ) * h_squared_speed

end TimeParam

end
