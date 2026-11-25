module

public import Mathlib
public import TimeParam.RestToRest

/-!
# Synchronizing several joints

Ruckig moves all joints from rest to rest so that they finish together.
With limits per joint, a synchronized motion is a family of joint motions
with one common duration. This file proves that the shortest common duration
is the largest of the shortest single-joint durations:

* `Motion.slowDown`: stretching a motion in time by `λ ≥ 1` keeps it within
  the limits, because velocity, acceleration, and jerk shrink by `λ`, `λ²`,
  and `λ³`.
* `IsFeasible.mono`: a joint that can arrive in time `T` can arrive in any
  later time.
* `synchronized_optimal`: the optimal synchronized duration is the maximum of
  the optimal joint durations.

`tests/test_bang_bang.py` checks that the library's Ruckig wrapper returns
that maximum.
-/

@[expose] public section

namespace TimeParam

namespace RestToRest

open Set intervalIntegral MeasureTheory

namespace Motion

variable {T : ℝ}

/-- The motion stretched in time by the factor `scale`. -/
noncomputable def slowDown (M : Motion T) (scale : ℝ) (h_scale : 1 ≤ scale) :
    Motion (scale * T) where
  position t := M.position (scale⁻¹ * t)
  velocity t := M.velocity (scale⁻¹ * t) / scale
  acceleration t := M.acceleration (scale⁻¹ * t) / scale ^ 2
  jerk t := M.jerk (scale⁻¹ * t) / scale ^ 3
  switches := (fun s => scale * s) '' M.switches
  countable_switches := M.countable_switches.image _
  hasDerivAt_position t := by
    have h_inner := (hasDerivAt_id t).const_mul scale⁻¹
    exact ((M.hasDerivAt_position (scale⁻¹ * t)).comp t h_inner).congr_deriv (by
      simp only [mul_one]; ring)
  hasDerivAt_velocity t := by
    have h_inner := (hasDerivAt_id t).const_mul scale⁻¹
    exact (((M.hasDerivAt_velocity (scale⁻¹ * t)).comp t h_inner).div_const scale).congr_deriv
      (by simp only [mul_one]; ring)
  continuous_acceleration :=
    (M.continuous_acceleration.comp (continuous_const.mul continuous_id)).div_const _
  hasDerivAt_acceleration t h_t := by
    have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos h_scale
    have h_inside : scale⁻¹ * t ∈ Ioo 0 T \ M.switches := by
      refine ⟨⟨by have := h_t.1.1; positivity, ?_⟩, fun h_switch => h_t.2 ⟨_, h_switch, ?_⟩⟩
      · rw [inv_mul_lt_iff₀ h_scale_pos]
        exact h_t.1.2
      · field_simp
    have h_inner := (hasDerivAt_id t).const_mul scale⁻¹
    exact (((M.hasDerivAt_acceleration _ h_inside).comp t h_inner).div_const
      (scale ^ 2)).congr_deriv (by simp only [mul_one]; ring)
  integrable_jerk := by
    have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos h_scale
    have h_composed := M.integrable_jerk.comp_mul_left (c := scale⁻¹)
    rw [zero_div, div_inv_eq_mul, mul_comm] at h_composed
    exact h_composed.div_const _
  position_start := by simpa using M.position_start
  velocity_start := by simp [M.velocity_start]
  velocity_end := by
    have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos h_scale
    simp [inv_mul_cancel_left₀ h_scale_pos.ne', M.velocity_end]
  acceleration_start := by simp [M.acceleration_start]
  acceleration_end := by
    have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos h_scale
    simp [inv_mul_cancel_left₀ h_scale_pos.ne', M.acceleration_end]

theorem slowDown_withinLimits {M : Motion T} {V A J scale : ℝ} (h_scale : 1 ≤ scale)
    (h_limits : WithinLimits M V A J) :
    WithinLimits (M.slowDown scale h_scale) V A J := by
  have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos h_scale
  have h_inside : ∀ t ∈ Icc 0 (scale * T), scale⁻¹ * t ∈ Icc 0 T := fun t h_t =>
    ⟨by have := h_t.1; positivity, by
      rw [inv_mul_le_iff₀ h_scale_pos]; exact h_t.2⟩
  have h_shrink : ∀ (value limit : ℝ) (n : ℕ), |value| ≤ limit →
      |value / scale ^ n| ≤ limit := fun value limit n h_value => by
    have h_power : 1 ≤ scale ^ n := one_le_pow₀ h_scale
    have h_limit_nonneg : 0 ≤ limit := (abs_nonneg value).trans h_value
    rw [abs_div, abs_of_pos (pow_pos h_scale_pos n), div_le_iff₀ (pow_pos h_scale_pos n)]
    nlinarith [mul_le_mul_of_nonneg_left h_power h_limit_nonneg]
  refine ⟨fun t h_t => ?_, fun t h_t => ?_, fun t h_t => ?_⟩
  · have h_velocity := h_shrink _ _ 1 (h_limits.velocity _ (h_inside t h_t))
    rwa [pow_one] at h_velocity
  · exact h_shrink _ _ 2 (h_limits.acceleration _ (h_inside t h_t))
  · exact h_shrink _ _ 3 (h_limits.jerk _ (h_inside t h_t))

theorem slowDown_position_end (M : Motion T) {scale : ℝ} (h_scale : 1 ≤ scale) :
    (M.slowDown scale h_scale).position (scale * T) = M.position T := by
  have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos h_scale
  simp [slowDown, inv_mul_cancel_left₀ h_scale_pos.ne']

end Motion

/-- One joint can move `D` from rest to rest in time `T` within its limits. -/
def IsFeasible (V A J D T : ℝ) : Prop :=
  ∃ M : Motion T, WithinLimits M V A J ∧ M.position T = D

/-- A joint that arrives in time `T` can arrive in any later time. -/
theorem IsFeasible.mono {V A J D T T' : ℝ} (h_feasible : IsFeasible V A J D T) (h_time : 0 < T)
    (h_later : T ≤ T') : IsFeasible V A J D T' := by
  obtain ⟨M, h_limits, h_distance⟩ := h_feasible
  have h_scale : 1 ≤ T' / T := (one_le_div h_time).mpr h_later
  have h_duration : T' / T * T = T' := by field_simp
  rw [← h_duration]
  exact ⟨M.slowDown (T' / T) h_scale, Motion.slowDown_withinLimits h_scale h_limits,
    by rw [Motion.slowDown_position_end, h_distance]⟩

/-- Joints with separate limits finish together in time `T` exactly when
each of them can finish in time `T`. -/
def IsSynchronizedFeasible {n : ℕ} (V A J D : Fin (n + 1) → ℝ) (T : ℝ) : Prop :=
  ∀ k, IsFeasible (V k) (A k) (J k) (D k) T

/-- The shortest synchronized duration is the longest of the shortest
single-joint durations. -/
theorem synchronized_optimal {n : ℕ} {V A J D shortest : Fin (n + 1) → ℝ}
    (h_positive : ∀ k, 0 < shortest k)
    (h_attained : ∀ k, IsFeasible (V k) (A k) (J k) (D k) (shortest k))
    (h_lower : ∀ k T, IsFeasible (V k) (A k) (J k) (D k) T → shortest k ≤ T) :
    let longest := Finset.univ.sup' Finset.univ_nonempty shortest
    IsSynchronizedFeasible V A J D longest ∧
      ∀ T, IsSynchronizedFeasible V A J D T → longest ≤ T := by
  intro longest
  refine ⟨fun k => (h_attained k).mono (h_positive k) ?_, fun T h_feasible => ?_⟩
  · exact Finset.le_sup' shortest (Finset.mem_univ k)
  · exact Finset.sup'_le _ _ fun k _ => h_lower k T (h_feasible k)

end RestToRest

end TimeParam

end
