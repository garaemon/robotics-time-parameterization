module

public import Mathlib

/-!
# Lower bounds on rest-to-rest motion time

Time-optimal profiles are bang-bang: the limited derivative always sits at
one of its bounds. This file proves the matching lower bounds on the time
`T` needed to move a distance `D` from rest to rest:

* `displacement_le_of_acceleration_bound`: with `|ẍ| ≤ A`, `D ≤ A T² / 4`,
  so `T ≥ 2 √(D / A)`. Full acceleration for `T / 2` followed by full
  deceleration attains the bound. This is the profile that numerical
  integration builds on a straight path without a velocity limit.
* `displacement_le_of_jerk_bound`: with `|x⃛| ≤ J` and rest in acceleration
  at both ends, `D ≤ J T³ / 32`, so `T ≥ (32 D / J)^{1/3}`. Jerk `+J, -J,
  -J, +J` for `T / 4` each attains the bound. This is Ruckig's profile when
  the velocity and acceleration limits are not active.

The limited derivative may jump at countably many switch times, so both
results cover the bang-bang profiles themselves.
-/

@[expose] public section

namespace TimeParam

namespace BangBang

open Set intervalIntegral MeasureTheory

/-- Integrates a polynomial given by an antiderivative. -/
theorem integral_of_antiderivative {f F : ℝ → ℝ} {a b : ℝ} (h_continuous : Continuous f)
    (h_derivative : ∀ t, HasDerivAt F (f t) t) : ∫ t in a..b, f t = F b - F a :=
  integral_eq_sub_of_hasDerivAt (fun t _ => h_derivative t) (h_continuous.intervalIntegrable _ _)

/-- Moving `D` from rest to rest with `|ẍ| ≤ A` takes `D ≤ A T² / 4`. -/
theorem displacement_le_of_acceleration_bound {x v a : ℝ → ℝ} {T A : ℝ} (h_time : 0 ≤ T)
    {switches : Set ℝ} (h_countable : switches.Countable)
    (h_position : ∀ t, HasDerivAt x (v t) t) (h_velocity_continuous : Continuous v)
    (h_velocity : ∀ t ∈ Ioo 0 T \ switches, HasDerivAt v (a t) t)
    (h_integrable : IntervalIntegrable a volume 0 T)
    (h_bound : ∀ t ∈ Icc 0 T, |a t| ≤ A)
    (h_start : x 0 = 0) (h_rest_start : v 0 = 0) (h_rest_end : v T = 0) :
    x T ≤ A * T ^ 2 / 4 := by
  -- The weight `T / 2 - t` turns the displacement into an integral of `a`.
  have h_identity : ∫ t in (0 : ℝ)..T, (T / 2 - t) * a t = x T := by
    have h_fundamental := integral_eq_of_hasDerivAt_off_countable_of_le
      (fun t => (T / 2 - t) * v t + x t) (fun t => (T / 2 - t) * a t) h_time h_countable
      (((continuous_const.sub continuous_id).mul h_velocity_continuous).add
        (continuous_iff_continuousAt.mpr fun t => (h_position t).continuousAt)).continuousOn
      (fun t h_t => by
        have h_derivative :=
          ((hasDerivAt_id t).const_sub (T / 2)).mul (h_velocity t h_t) |>.add (h_position t)
        convert h_derivative using 1
        · funext s
          simp
        · simp only [id]
          ring)
      (h_integrable.continuousOn_mul (by fun_prop))
    rw [h_fundamental]
    simp [h_start, h_rest_start, h_rest_end]
  have h_weighted_integrable : IntervalIntegrable (fun t => (T / 2 - t) * a t) volume 0 T :=
    h_integrable.continuousOn_mul (by fun_prop)
  have h_pointwise : ∀ t ∈ Icc 0 T, (T / 2 - t) * a t ≤ A * |T / 2 - t| := by
    intro t h_t
    calc (T / 2 - t) * a t ≤ |(T / 2 - t) * a t| := le_abs_self _
      _ = |T / 2 - t| * |a t| := abs_mul _ _
      _ ≤ |T / 2 - t| * A := mul_le_mul_of_nonneg_left (h_bound t h_t) (abs_nonneg _)
      _ = A * |T / 2 - t| := mul_comm _ _
  have h_integral_bound := integral_mono_on h_time h_weighted_integrable
    ((by fun_prop : Continuous fun t : ℝ => A * |T / 2 - t|).intervalIntegrable _ _)
    h_pointwise
  have h_abs_integral : ∫ t in (0 : ℝ)..T, A * |T / 2 - t| = A * T ^ 2 / 4 := by
    have h_split := integral_add_adjacent_intervals
      ((by fun_prop : Continuous fun t : ℝ => A * |T / 2 - t|).intervalIntegrable (μ := volume) 0 (T / 2))
      ((by fun_prop : Continuous fun t : ℝ => A * |T / 2 - t|).intervalIntegrable (μ := volume) (T / 2) T)
    rw [← h_split]
    have h_first : ∫ t in (0 : ℝ)..T / 2, A * |T / 2 - t| =
        ∫ t in (0 : ℝ)..T / 2, A * (T / 2 - t) := by
      refine integral_congr fun t h_t => ?_
      rw [uIcc_of_le (by linarith)] at h_t
      rw [abs_of_nonneg (by linarith [h_t.2])]
    have h_second : ∫ t in T / 2..T, A * |T / 2 - t| = ∫ t in T / 2..T, A * (t - T / 2) := by
      refine integral_congr fun t h_t => ?_
      rw [uIcc_of_le (by linarith)] at h_t
      rw [abs_of_nonpos (by linarith [h_t.1])]
      ring
    rw [h_first, h_second,
      integral_of_antiderivative (F := fun t => A * (T / 2 * t - t ^ 2 / 2)) (by fun_prop)
        (fun t => ((((hasDerivAt_id t).const_mul (T / 2)).sub
          ((hasDerivAt_pow 2 t).div_const 2)).const_mul A).congr_deriv (by norm_num)),
      integral_of_antiderivative (F := fun t => A * (t ^ 2 / 2 - T / 2 * t)) (by fun_prop)
        (fun t => ((((hasDerivAt_pow 2 t).div_const 2).sub
          ((hasDerivAt_id t).const_mul (T / 2))).const_mul A).congr_deriv (by norm_num))]
    ring
  linarith

/-- `p t = (t - T/2)² / 2 - T² / 32`, the weight of the jerk bound. Its roots
`T / 4` and `3 T / 4` are the switch times of the optimal jerk profile. -/
noncomputable def jerkWeight (T t : ℝ) : ℝ := (t - T / 2) ^ 2 / 2 - T ^ 2 / 32

theorem hasDerivAt_jerkWeight (T t : ℝ) : HasDerivAt (jerkWeight T) (t - T / 2) t :=
  ((((hasDerivAt_id t).sub_const (T / 2)).pow 2).div_const 2 |>.sub_const (T ^ 2 / 32)).congr_deriv
    (by norm_num)

/-- `∫ J |p| = J T³ / 32` over `[0, T]`, computed piece by piece between the
roots of `p`. -/
theorem integral_abs_jerkWeight {T J : ℝ} (h_time : 0 ≤ T) :
    ∫ t in (0 : ℝ)..T, J * |jerkWeight T t| = J * T ^ 3 / 32 := by
  have h_continuous : Continuous fun t : ℝ => J * |jerkWeight T t| := by
    unfold jerkWeight
    fun_prop
  have h_split_first := integral_add_adjacent_intervals
    (h_continuous.intervalIntegrable (μ := volume) 0 (T / 4))
    (h_continuous.intervalIntegrable (μ := volume) (T / 4) T)
  have h_split_second := integral_add_adjacent_intervals
    (h_continuous.intervalIntegrable (μ := volume) (T / 4) (3 * T / 4))
    (h_continuous.intervalIntegrable (μ := volume) (3 * T / 4) T)
  rw [← h_split_first, ← h_split_second]
  have h_piece : ∀ (lower upper sign : ℝ), lower ≤ upper →
      (∀ t ∈ Icc lower upper, |jerkWeight T t| = sign * jerkWeight T t) →
      ∫ t in lower..upper, J * |jerkWeight T t| =
        J * sign * (((upper - T / 2) ^ 3 / 6 - T ^ 2 / 32 * upper) -
          ((lower - T / 2) ^ 3 / 6 - T ^ 2 / 32 * lower)) := by
    intro lower upper sign h_order h_sign
    rw [integral_congr (g := fun t => J * sign * jerkWeight T t) fun t h_t => by
      rw [uIcc_of_le h_order] at h_t
      simp only
      rw [h_sign t h_t]
      ring]
    rw [integral_of_antiderivative (F := fun t => J * sign * ((t - T / 2) ^ 3 / 6 - T ^ 2 / 32 * t))
      (by unfold jerkWeight; fun_prop) fun t =>
        ((((((hasDerivAt_id t).sub_const (T / 2)).pow 3).div_const 6).sub
          ((hasDerivAt_id t).const_mul (T ^ 2 / 32))).const_mul (J * sign)).congr_deriv
          (by unfold jerkWeight; simp only [id]; ring)]
    ring
  rw [h_piece 0 (T / 4) 1 (by linarith) fun t h_t => by
        rw [one_mul, abs_of_nonneg]
        unfold jerkWeight
        nlinarith [h_t.1, h_t.2],
      h_piece (T / 4) (3 * T / 4) (-1) (by linarith) fun t h_t => by
        rw [neg_one_mul, abs_of_nonpos]
        unfold jerkWeight
        nlinarith [h_t.1, h_t.2],
      h_piece (3 * T / 4) T 1 (by linarith) fun t h_t => by
        rw [one_mul, abs_of_nonneg]
        unfold jerkWeight
        nlinarith [h_t.1, h_t.2]]
  ring

/-- Moving `D` from rest to rest, with zero acceleration at both ends and
`|x⃛| ≤ J`, takes `D ≤ J T³ / 32`. -/
theorem displacement_le_of_jerk_bound {x v a j : ℝ → ℝ} {T J : ℝ} (h_time : 0 ≤ T)
    {switches : Set ℝ} (h_countable : switches.Countable)
    (h_position : ∀ t, HasDerivAt x (v t) t) (h_velocity : ∀ t, HasDerivAt v (a t) t)
    (h_acceleration_continuous : Continuous a)
    (h_acceleration : ∀ t ∈ Ioo 0 T \ switches, HasDerivAt a (j t) t)
    (h_integrable : IntervalIntegrable j volume 0 T)
    (h_bound : ∀ t ∈ Icc 0 T, |j t| ≤ J)
    (h_start : x 0 = 0) (h_rest_start : v 0 = 0) (h_rest_end : v T = 0)
    (h_still_start : a 0 = 0) (h_still_end : a T = 0) :
    x T ≤ J * T ^ 3 / 32 := by
  have h_velocity_continuous : Continuous v :=
    continuous_iff_continuousAt.mpr fun t => (h_velocity t).continuousAt
  have h_position_continuous : Continuous x :=
    continuous_iff_continuousAt.mpr fun t => (h_position t).continuousAt
  -- The weight turns the displacement into an integral of the jerk.
  have h_identity : ∫ t in (0 : ℝ)..T, jerkWeight T t * j t = x T := by
    have h_fundamental := integral_eq_of_hasDerivAt_off_countable_of_le
      (fun t => jerkWeight T t * a t - (t - T / 2) * v t + x t)
      (fun t => jerkWeight T t * j t) h_time h_countable
      (by unfold jerkWeight; fun_prop)
      (fun t h_t => ((((hasDerivAt_jerkWeight T t).mul (h_acceleration t h_t)).sub
        (((hasDerivAt_id t).sub_const (T / 2)).mul (h_velocity t))).add
          (h_position t)).congr_deriv (by simp only [id]; ring))
      (h_integrable.continuousOn_mul (by unfold jerkWeight; fun_prop))
    rw [h_fundamental]
    simp [h_start, h_rest_start, h_rest_end, h_still_start, h_still_end]
  have h_pointwise : ∀ t ∈ Icc 0 T, jerkWeight T t * j t ≤ J * |jerkWeight T t| := by
    intro t h_t
    calc jerkWeight T t * j t ≤ |jerkWeight T t * j t| := le_abs_self _
      _ = |jerkWeight T t| * |j t| := abs_mul _ _
      _ ≤ |jerkWeight T t| * J := mul_le_mul_of_nonneg_left (h_bound t h_t) (abs_nonneg _)
      _ = J * |jerkWeight T t| := mul_comm _ _
  have h_integral_bound := integral_mono_on h_time
    (h_integrable.continuousOn_mul (by unfold jerkWeight; fun_prop))
    ((by unfold jerkWeight; fun_prop : Continuous fun t : ℝ => J * |jerkWeight T t|).intervalIntegrable
      _ _)
    h_pointwise
  rw [h_identity, integral_abs_jerkWeight h_time] at h_integral_bound
  exact h_integral_bound

end BangBang

end TimeParam

end
