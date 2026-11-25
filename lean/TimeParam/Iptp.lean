module

public import Mathlib

/-!
# What IPTP guarantees

The iterative parabolic time parameterization (IPTP) of MoveIt works on the
waypoints only. `src/timeparam/algorithms/iptp.py` ports it:

* `compute_velocity_limited_durations` gives each segment the duration
  `max_j |Δq_j| / v_j`.
* `find_stretched_duration` multiplies one of two neighboring durations by
  `1.01` until the finite-difference acceleration
  `2 (Δq₂ / t₂ - Δq₁ / t₁) / (t₁ + t₂)` at the shared waypoint fits the
  limit.

This file proves that the first step keeps every segment velocity within its
limit and that the stretching loop terminates for any positive limit.
`TimeParam.QuinticOvershoot` shows what IPTP does not guarantee: the motion
between waypoints can still exceed the acceleration limit.
-/

@[expose] public section

namespace TimeParam

namespace Iptp

/-- The segment velocity of a joint stays within its limit when the segment
takes at least `|Δq| / v`. -/
theorem segment_velocity_le {displacement limit duration : ℝ} (h_limit : 0 < limit)
    (h_duration : 0 < duration) (h_long_enough : |displacement| / limit ≤ duration) :
    |displacement / duration| ≤ limit := by
  rw [abs_div, abs_of_pos h_duration, div_le_iff₀ h_duration]
  rw [div_le_iff₀ h_limit] at h_long_enough
  linarith

/-- The duration `max_j |Δq_j| / v_j` is long enough for every joint. -/
theorem velocity_limited_duration_le {n : ℕ} (displacement limit : Fin (n + 1) → ℝ)
    (j : Fin (n + 1)) :
    |displacement j| / limit j ≤
      Finset.univ.sup' Finset.univ_nonempty fun k => |displacement k| / limit k :=
  Finset.le_sup' (fun k => |displacement k| / limit k) (Finset.mem_univ j)

/-- The finite-difference acceleration at the waypoint between two
segments. -/
noncomputable def finiteDifferenceAcceleration (before after beforeDuration afterDuration : ℝ) :
    ℝ :=
  2 * (after / afterDuration - before / beforeDuration) / (beforeDuration + afterDuration)

/-- A long enough first segment brings the acceleration under any positive
limit. -/
theorem acceleration_le_of_long_before {before after beforeDuration afterDuration limit : ℝ}
    (h_before : 0 < beforeDuration) (h_after : 0 < afterDuration) (h_limit : 0 < limit)
    {stretched : ℝ} (h_stretched : beforeDuration ≤ stretched)
    (h_long : 2 * (|after| / afterDuration + |before| / beforeDuration) / limit ≤ stretched) :
    |finiteDifferenceAcceleration before after stretched afterDuration| ≤ limit := by
  have h_stretched_pos : 0 < stretched := lt_of_lt_of_le h_before h_stretched
  have h_sum_pos : 0 < stretched + afterDuration := by linarith
  have h_numerator : |after / afterDuration - before / stretched| ≤
      |after| / afterDuration + |before| / beforeDuration := by
    calc |after / afterDuration - before / stretched|
        ≤ |after / afterDuration| + |before / stretched| := abs_sub _ _
      _ = |after| / afterDuration + |before| / stretched := by
          rw [abs_div, abs_div, abs_of_pos h_after, abs_of_pos h_stretched_pos]
      _ ≤ |after| / afterDuration + |before| / beforeDuration := by
          gcongr
  unfold finiteDifferenceAcceleration
  rw [abs_div, abs_mul, abs_two, abs_of_pos h_sum_pos, div_le_iff₀ h_sum_pos]
  rw [div_le_iff₀ h_limit] at h_long
  nlinarith [abs_nonneg (after / afterDuration - before / stretched)]

/-- Stretching the first segment by `1.01` again and again terminates. -/
theorem stretch_before_terminates {before after beforeDuration afterDuration limit : ℝ}
    (h_before : 0 < beforeDuration) (h_after : 0 < afterDuration) (h_limit : 0 < limit) :
    ∃ k : ℕ, |finiteDifferenceAcceleration before after
      ((101 / 100 : ℝ) ^ k * beforeDuration) afterDuration| ≤ limit := by
  obtain ⟨k, h_unbounded⟩ := pow_unbounded_of_one_lt
    (2 * (|after| / afterDuration + |before| / beforeDuration) / limit / beforeDuration)
    (by norm_num : (1 : ℝ) < 101 / 100)
  refine ⟨k, acceleration_le_of_long_before h_before h_after h_limit ?_ ?_⟩
  · exact le_mul_of_one_le_left h_before.le (one_le_pow₀ (by norm_num))
  · rw [div_lt_iff₀ h_before] at h_unbounded
    exact h_unbounded.le

/-- Stretching the second segment terminates too, since the formula is
symmetric up to sign. -/
theorem stretch_after_terminates {before after beforeDuration afterDuration limit : ℝ}
    (h_before : 0 < beforeDuration) (h_after : 0 < afterDuration) (h_limit : 0 < limit) :
    ∃ k : ℕ, |finiteDifferenceAcceleration before after beforeDuration
      ((101 / 100 : ℝ) ^ k * afterDuration)| ≤ limit := by
  obtain ⟨k, h_bound⟩ := stretch_before_terminates (before := after) (after := before)
    h_after h_before h_limit
  refine ⟨k, ?_⟩
  have h_symmetric : finiteDifferenceAcceleration before after beforeDuration
      ((101 / 100 : ℝ) ^ k * afterDuration) =
      -finiteDifferenceAcceleration after before ((101 / 100 : ℝ) ^ k * afterDuration)
        beforeDuration := by
    unfold finiteDifferenceAcceleration
    rw [add_comm beforeDuration]
    ring
  rw [h_symmetric, abs_neg]
  exact h_bound

end Iptp

end TimeParam

end
