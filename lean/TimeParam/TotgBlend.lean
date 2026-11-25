module

public import Mathlib

/-!
# Geometry of the TOTG circular blend

Kunz and Stilman, "Time-Optimal Trajectory Generation for Path Following
with Bounded Acceleration and Velocity", RSS 2012, replace each corner of a
waypoint path with a circular arc. `build_corner_arc` in
`src/timeparam/path.py` builds the arc with MoveIt's formulas:

* The path enters the corner `c` along the unit direction `u` and leaves
  along the unit direction `v`. The turn angle is `α = 2θ`.
* The arc starts at `c - ℓ u` and ends at `c + ℓ v` for the blend distance
  `ℓ`.
* The radius is `r = ℓ / tan θ`. The center lies on the bisector,
  `c + (r / cos θ) (v - u) / ‖v - u‖`.

This file proves that the arc joins both segments with matching tangents and
that its distance to the corner is `ℓ (1 - cos θ) / sin θ`. Choosing
`ℓ ≤ δ sin θ / (1 - cos θ)`, as the code does, keeps the path within `δ` of
every corner.

The proofs take `s = sin θ` and `k = cos θ` as parameters, so they need no
trigonometry. `BlendCorner.ofTurnAngle` derives them from a turn angle.
-/

@[expose] public section

namespace TimeParam

open Real

variable {E : Type*} [NormedAddCommGroup E] [InnerProductSpace ℝ E]

/-- A corner to blend, with the sine and cosine of half the turn angle. -/
structure BlendCorner (E : Type*) [NormedAddCommGroup E] [InnerProductSpace ℝ E] where
  corner : E
  incoming : E
  outgoing : E
  /-- `sin θ` for half the turn angle `θ`. -/
  halfSin : ℝ
  /-- `cos θ` for half the turn angle `θ`. -/
  halfCos : ℝ
  /-- The blend distance `ℓ` from the corner to each end of the arc. -/
  distance : ℝ
  norm_incoming : ‖incoming‖ = 1
  norm_outgoing : ‖outgoing‖ = 1
  inner_directions : inner ℝ incoming outgoing = halfCos ^ 2 - halfSin ^ 2
  halfSin_pos : 0 < halfSin
  halfCos_pos : 0 < halfCos
  pythagoras : halfSin ^ 2 + halfCos ^ 2 = 1
  distance_pos : 0 < distance

namespace BlendCorner

variable (B : BlendCorner E)

/-- `r = ℓ / tan θ`. -/
noncomputable def radius : ℝ := B.distance * B.halfCos / B.halfSin

/-- The center as the code computes it: `r / cos θ` along the unit
bisector. -/
noncomputable def center : E :=
  B.corner + (B.radius / B.halfCos) •
    (‖B.outgoing - B.incoming‖⁻¹ • (B.outgoing - B.incoming))

noncomputable def arcStart : E := B.corner - B.distance • B.incoming

noncomputable def arcEnd : E := B.corner + B.distance • B.outgoing

/-- The unit vector from the center to the arc start. -/
noncomputable def xAxis : E := B.radius⁻¹ • (B.arcStart - B.center)

/-- The arc point at the angle with cosine `cos_φ` and sine `sin_φ`. The code
evaluates `center + r (cos φ x + sin φ y)` with `y = incoming`. -/
noncomputable def arcPoint (cos_φ sin_φ : ℝ) : E :=
  B.center + B.radius • (cos_φ • B.xAxis + sin_φ • B.incoming)

/-- The unit tangent of the arc at the same angle. -/
noncomputable def arcTangent (cos_φ sin_φ : ℝ) : E :=
  (-sin_φ) • B.xAxis + cos_φ • B.incoming

theorem radius_pos : 0 < B.radius := by
  unfold radius
  have := B.distance_pos
  have := B.halfCos_pos
  have := B.halfSin_pos
  positivity

/-- The squared norm of a combination of the two directions. -/
theorem norm_sq_combination (a b : ℝ) :
    ‖a • B.incoming + b • B.outgoing‖ ^ 2 =
      a ^ 2 + b ^ 2 + 2 * a * b * (B.halfCos ^ 2 - B.halfSin ^ 2) := by
  rw [norm_add_sq_real, norm_smul, norm_smul, real_inner_smul_left, real_inner_smul_right,
    B.inner_directions, B.norm_incoming, B.norm_outgoing, Real.norm_eq_abs,
    Real.norm_eq_abs, mul_pow, mul_pow, sq_abs, sq_abs]
  ring

theorem inner_combination_incoming (a b : ℝ) :
    inner ℝ (a • B.incoming + b • B.outgoing) B.incoming =
      a + b * (B.halfCos ^ 2 - B.halfSin ^ 2) := by
  rw [inner_add_left, real_inner_smul_left, real_inner_smul_left, real_inner_self_eq_norm_sq,
    B.norm_incoming, real_inner_comm, B.inner_directions]
  ring

theorem inner_combination_outgoing (a b : ℝ) :
    inner ℝ (a • B.incoming + b • B.outgoing) B.outgoing =
      a * (B.halfCos ^ 2 - B.halfSin ^ 2) + b := by
  rw [inner_add_left, real_inner_smul_left, real_inner_smul_left, real_inner_self_eq_norm_sq,
    B.norm_outgoing, B.inner_directions]
  ring

omit [InnerProductSpace ℝ E] in
theorem norm_eq_of_sq {w : E} {r : ℝ} (h_square : ‖w‖ ^ 2 = r ^ 2) (h_nonneg : 0 ≤ r) :
    ‖w‖ = r := by
  have h_abs := congrArg Real.sqrt h_square
  rwa [Real.sqrt_sq (norm_nonneg _), Real.sqrt_sq h_nonneg] at h_abs

/-- The two directions are `2 sin θ` apart. -/
theorem norm_outgoing_sub_incoming : ‖B.outgoing - B.incoming‖ = 2 * B.halfSin := by
  have h_combination : B.outgoing - B.incoming = (-1 : ℝ) • B.incoming + (1 : ℝ) • B.outgoing := by
    module
  refine norm_eq_of_sq ?_ (by linarith [B.halfSin_pos])
  rw [h_combination, norm_sq_combination]
  linear_combination (-2) * B.pythagoras

/-- The center in the coordinates of the two directions. -/
theorem center_eq :
    B.center = B.corner + (B.distance / (2 * B.halfSin ^ 2)) • (B.outgoing - B.incoming) := by
  have h_sin := B.halfSin_pos
  have h_cos := B.halfCos_pos
  rw [center, norm_outgoing_sub_incoming, smul_smul, radius]
  congr 2
  field_simp

/-- Offsets from the center in the coordinates of the two directions. -/
theorem arcStart_sub_center :
    B.arcStart - B.center =
      (-(B.distance * (1 - 1 / (2 * B.halfSin ^ 2)))) • B.incoming +
        (-(B.distance / (2 * B.halfSin ^ 2))) • B.outgoing := by
  rw [arcStart, center_eq]
  have h_sin := B.halfSin_pos.ne'
  module

theorem arcEnd_sub_center :
    B.arcEnd - B.center =
      (B.distance / (2 * B.halfSin ^ 2)) • B.incoming +
        (B.distance * (1 - 1 / (2 * B.halfSin ^ 2))) • B.outgoing := by
  rw [arcEnd, center_eq]
  module

/-- The arc starts on the circle. -/
theorem norm_arcStart_sub_center : ‖B.arcStart - B.center‖ = B.radius := by
  have h_sin := B.halfSin_pos
  refine norm_eq_of_sq ?_ B.radius_pos.le
  rw [arcStart_sub_center, norm_sq_combination, radius]
  field_simp
  linear_combination (-2 * B.distance ^ 2) * B.pythagoras

/-- The arc ends on the circle. -/
theorem norm_arcEnd_sub_center : ‖B.arcEnd - B.center‖ = B.radius := by
  have h_sin := B.halfSin_pos
  refine norm_eq_of_sq ?_ B.radius_pos.le
  rw [arcEnd_sub_center, norm_sq_combination, radius]
  field_simp
  linear_combination (-2 * B.distance ^ 2) * B.pythagoras

/-- The radius at the arc start is perpendicular to the incoming segment. -/
theorem inner_arcStart_sub_center_incoming :
    inner ℝ (B.arcStart - B.center) B.incoming = 0 := by
  have h_sin := B.halfSin_pos
  rw [arcStart_sub_center, inner_combination_incoming]
  field_simp
  linear_combination (-B.distance) * B.pythagoras

/-- The radius at the arc end is perpendicular to the outgoing segment. -/
theorem inner_arcEnd_sub_center_outgoing :
    inner ℝ (B.arcEnd - B.center) B.outgoing = 0 := by
  have h_sin := B.halfSin_pos
  rw [arcEnd_sub_center, inner_combination_outgoing]
  field_simp
  linear_combination B.distance * B.pythagoras

theorem xAxis_eq :
    B.xAxis =
      (-(B.halfSin / B.halfCos) * (1 - 1 / (2 * B.halfSin ^ 2))) • B.incoming +
        (-(B.halfSin / B.halfCos) / (2 * B.halfSin ^ 2)) • B.outgoing := by
  have h_sin := B.halfSin_pos.ne'
  have h_cos := B.halfCos_pos.ne'
  have h_distance := B.distance_pos.ne'
  rw [xAxis, arcStart_sub_center, radius, smul_add, smul_smul, smul_smul]
  congr 2 <;> field_simp

/-- At angle zero the arc sits at its start and moves along `incoming`. -/
theorem arcPoint_start : B.arcPoint 1 0 = B.arcStart := by
  rw [arcPoint, xAxis]
  have h_radius := B.radius_pos.ne'
  simp only [zero_smul, add_zero, smul_smul, one_mul, mul_inv_cancel₀ h_radius, one_smul]
  abel

theorem arcTangent_start : B.arcTangent 1 0 = B.incoming := by
  simp [arcTangent]

/-- Two combinations of the directions agree when their coefficients do. -/
theorem combination_congr {p q p' q' : ℝ} (h_first : p = p') (h_second : q = q') :
    p • B.incoming + q • B.outgoing = p' • B.incoming + q' • B.outgoing := by
  rw [h_first, h_second]

/-- After the turn angle `2θ` the arc sits at its end. -/
theorem arcPoint_end :
    B.arcPoint (B.halfCos ^ 2 - B.halfSin ^ 2) (2 * B.halfSin * B.halfCos) = B.arcEnd := by
  have h_sin := B.halfSin_pos.ne'
  have h_cos := B.halfCos_pos.ne'
  have h_end : B.arcEnd = B.center + (B.arcEnd - B.center) := by abel
  have h_regroup : ∀ r c s p q : ℝ,
      r • (c • (p • B.incoming + q • B.outgoing) + s • B.incoming) =
        (r * c * p + r * s) • B.incoming + (r * c * q) • B.outgoing := by
    intros
    module
  rw [arcPoint, h_end, arcEnd_sub_center, xAxis_eq, h_regroup]
  congr 1
  apply combination_congr
  · rw [radius]
    field_simp
    linear_combination (B.distance * (2 * B.halfSin ^ 2 + 1)) * B.pythagoras
  · rw [radius]
    field_simp
    linear_combination (-B.distance) * B.pythagoras

/-- After the turn angle `2θ` the arc moves along `outgoing`. -/
theorem arcTangent_end :
    B.arcTangent (B.halfCos ^ 2 - B.halfSin ^ 2) (2 * B.halfSin * B.halfCos) = B.outgoing := by
  have h_sin := B.halfSin_pos.ne'
  have h_cos := B.halfCos_pos.ne'
  have h_regroup : ∀ c s p q : ℝ,
      (-s) • (p • B.incoming + q • B.outgoing) + c • B.incoming =
        (-s * p + c) • B.incoming + (-s * q) • B.outgoing := by
    intros
    module
  have h_target : B.outgoing = (0 : ℝ) • B.incoming + (1 : ℝ) • B.outgoing := by module
  rw [arcTangent, xAxis_eq, h_regroup]
  conv_rhs => rw [h_target]
  apply combination_congr
  · field_simp
    linear_combination B.pythagoras
  · field_simp

/-- The corner is `ℓ / sin θ` from the center. -/
theorem norm_corner_sub_center : ‖B.corner - B.center‖ = B.distance / B.halfSin := by
  have h_sin := B.halfSin_pos
  rw [center_eq, sub_add_cancel_left, norm_neg, norm_smul, norm_outgoing_sub_incoming,
    Real.norm_eq_abs, abs_of_pos (by have := B.distance_pos; positivity)]
  field_simp

/-- No point of the blend circle comes closer to the corner than
`ℓ (1 - cos θ) / sin θ`. -/
theorem deviation_le_dist_of_mem_circle {p : E} (h_circle : ‖p - B.center‖ = B.radius) :
    B.distance * (1 - B.halfCos) / B.halfSin ≤ ‖p - B.corner‖ := by
  have h_triangle := norm_sub_le_norm_sub_add_norm_sub B.corner p B.center
  rw [norm_corner_sub_center, ← norm_neg (B.corner - p), neg_sub, h_circle, radius] at h_triangle
  have h_sin := B.halfSin_pos
  rw [div_le_iff₀ h_sin]
  rw [div_le_iff₀ h_sin] at h_triangle
  have h_split : B.distance * B.halfCos / B.halfSin * B.halfSin = B.distance * B.halfCos := by
    field_simp
  nlinarith [h_split]

/-- The arc midpoint, at angle `θ`, attains that distance. -/
theorem dist_arcPoint_middle :
    ‖B.arcPoint B.halfCos B.halfSin - B.corner‖ = B.distance * (1 - B.halfCos) / B.halfSin := by
  have h_sin := B.halfSin_pos
  have h_cos := B.halfCos_pos
  have h_middle : B.arcPoint B.halfCos B.halfSin - B.corner =
      (B.distance * (1 - B.halfCos) / (2 * B.halfSin ^ 2)) • (B.outgoing - B.incoming) := by
    have h_regroup : ∀ a r c s p q : ℝ,
        B.corner + a • (B.outgoing - B.incoming) +
            r • (c • (p • B.incoming + q • B.outgoing) + s • B.incoming) - B.corner =
          (-a + r * c * p + r * s) • B.incoming + (a + r * c * q) • B.outgoing := by
      intros
      module
    have h_difference : ∀ m : ℝ, m • (B.outgoing - B.incoming) =
        (-m) • B.incoming + m • B.outgoing := by
      intros
      module
    rw [arcPoint, xAxis_eq, center_eq, h_regroup, h_difference]
    have h_sin' := h_sin.ne'
    have h_cos' := h_cos.ne'
    apply combination_congr
    · rw [radius]
      field_simp
      linear_combination (0 : ℝ) * B.pythagoras
    · rw [radius]
      field_simp
      linear_combination (0 : ℝ) * B.pythagoras
  have h_cos_le : B.halfCos ≤ 1 := by nlinarith [B.pythagoras, sq_nonneg B.halfSin]
  have h_coefficient : 0 ≤ B.distance * (1 - B.halfCos) / (2 * B.halfSin ^ 2) :=
    div_nonneg (mul_nonneg B.distance_pos.le (by linarith)) (by positivity)
  rw [h_middle, norm_smul, norm_outgoing_sub_incoming, Real.norm_eq_abs,
    abs_of_nonneg h_coefficient]
  field_simp

/-- MoveIt's choice of `ℓ` keeps the arc within `max_deviation` of the
corner. -/
theorem deviation_le {maxDeviation : ℝ}
    (h_distance : B.distance ≤ maxDeviation * B.halfSin / (1 - B.halfCos))
    (h_turn : B.halfCos < 1) :
    ‖B.arcPoint B.halfCos B.halfSin - B.corner‖ ≤ maxDeviation := by
  rw [dist_arcPoint_middle]
  have h_sin := B.halfSin_pos
  have h_gap : 0 < 1 - B.halfCos := by linarith
  rw [le_div_iff₀ h_gap] at h_distance
  rw [div_le_iff₀ h_sin]
  linarith

/-- The half-angle parameters of a turn angle `α ∈ (0, π)` between the unit
directions. -/
noncomputable def ofTurnAngle (corner incoming outgoing : E) (α distance : ℝ)
    (h_incoming : ‖incoming‖ = 1) (h_outgoing : ‖outgoing‖ = 1)
    (h_angle : inner ℝ incoming outgoing = Real.cos α) (h_lower : 0 < α) (h_upper : α < π)
    (h_distance : 0 < distance) : BlendCorner E where
  corner := corner
  incoming := incoming
  outgoing := outgoing
  halfSin := Real.sin (α / 2)
  halfCos := Real.cos (α / 2)
  distance := distance
  norm_incoming := h_incoming
  norm_outgoing := h_outgoing
  inner_directions := by
    rw [h_angle, ← Real.cos_two_mul', mul_div_cancel₀ α two_ne_zero]
  halfSin_pos := Real.sin_pos_of_pos_of_lt_pi (by linarith) (by linarith)
  halfCos_pos := Real.cos_pos_of_mem_Ioo ⟨by linarith, by linarith⟩
  pythagoras := Real.sin_sq_add_cos_sq _
  distance_pos := h_distance

end BlendCorner

end TimeParam

end
