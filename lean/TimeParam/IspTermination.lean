module

public import Mathlib
public import TimeParam.SplineSystem

/-!
# Termination of ISP's stretching loop

`compute_spline_timing` in `src/timeparam/algorithms/isp.py` repeats, without
an iteration cap:

1. Fit the clamped cubic spline of every joint to the current durations.
2. Stop when every knot acceleration satisfies `|a| ≤ L c²`, where `L` is
   the joint's acceleration limit and `c = 1.01` the convergence factor.
3. Otherwise multiply the two segments next to each violating knot by at
   least `1 + (c - 1) / 16`.

This file proves that the loop stops. A `Run` records what the loop
guarantees at each iteration `k`:

* Durations never shrink and grow by `1 + δ` next to a violating knot.
* The right-hand side of the spline system at a knot is at most
  `C / h`, where `h` is the duration of an adjacent segment. With waypoints
  that stay within a bounded distance, `abs_rhs_le` shows that
  `C = 12 Q / h_min` works for segment displacements `|Δq| ≤ Q`. ISP's
  `add_points` option moves two waypoints in every iteration, so for it
  `Q` must bound the moved points too.

`Run.terminates` then gives an iteration where every knot is within its
limit: a knot that violated forever would stretch its segment beyond any
bound, which drives its right-hand side, and with it its acceleration, under
the limit.
-/

@[expose] public section

namespace TimeParam

namespace IspTermination

open SplineSystem

/-- The data of ISP's loop for `d` joints, `m` knots, and `n` segments. -/
structure Run (d m n : ℕ) where
  durations : ℕ → Fin n → ℝ
  accelerations : ℕ → Fin d → Fin m → ℝ
  weights : ℕ → Fin d → Weights m
  /-- A segment next to each knot. -/
  segment : Fin m → Fin n
  /-- `L c²` for each joint. -/
  limit : Fin d → ℝ
  /-- `δ = (c - 1) / 16`. -/
  growth : ℝ
  /-- `C` for each joint. -/
  bound : Fin d → ℝ
  durations_pos : ∀ s, 0 < durations 0 s
  durations_mono : ∀ k s, durations k s ≤ durations (k + 1) s
  stretch : ∀ k j i, limit j < |accelerations k j i| →
    (1 + growth) * durations k (segment i) ≤ durations (k + 1) (segment i)
  rhs_bound : ∀ k j i,
    |row (weights k j) (accelerations k j) i| ≤ bound j / durations k (segment i)

namespace Run

variable {d m n : ℕ} (R : Run d m n)

theorem durations_mono_of_le (s : Fin n) {k k' : ℕ} (h_order : k ≤ k') :
    R.durations k s ≤ R.durations k' s := by
  induction k', h_order using Nat.le_induction with
  | base => exact le_rfl
  | succ k' _ h_inner => exact h_inner.trans (R.durations_mono k' s)

theorem durations_pos_all (k : ℕ) (s : Fin n) : 0 < R.durations k s :=
  (R.durations_pos s).trans_le (R.durations_mono_of_le s (Nat.zero_le k))

/-- A knot that violates again and again stretches its segment beyond any
power of `1 + δ`. -/
theorem durations_ge_pow (h_growth : 0 < R.growth) {j : Fin d} {i : Fin m}
    (h_frequent : ∀ K, ∃ k ≥ K, R.limit j < |R.accelerations k j i|) (N : ℕ) :
    ∃ K, ∀ k ≥ K, R.durations 0 (R.segment i) * (1 + R.growth) ^ N ≤
      R.durations k (R.segment i) := by
  induction N with
  | zero => exact ⟨0, fun k _ => by simpa using R.durations_mono_of_le _ (Nat.zero_le k)⟩
  | succ N h_inner =>
    obtain ⟨K, h_K⟩ := h_inner
    obtain ⟨k, h_k, h_violation⟩ := h_frequent K
    refine ⟨k + 1, fun k' h_k' => ?_⟩
    calc R.durations 0 (R.segment i) * (1 + R.growth) ^ (N + 1)
        = (1 + R.growth) * (R.durations 0 (R.segment i) * (1 + R.growth) ^ N) := by ring
      _ ≤ (1 + R.growth) * R.durations k (R.segment i) :=
          mul_le_mul_of_nonneg_left (h_K k h_k) (by linarith)
      _ ≤ R.durations (k + 1) (R.segment i) := R.stretch k j i h_violation
      _ ≤ R.durations k' (R.segment i) := R.durations_mono_of_le _ h_k'

/-- A knot that violates again and again eventually has a right-hand side
under the limit. -/
theorem eventually_rhs_le (h_growth : 0 < R.growth) {j : Fin d} {i : Fin m}
    (h_limit : 0 < R.limit j)
    (h_frequent : ∀ K, ∃ k ≥ K, R.limit j < |R.accelerations k j i|) :
    ∃ K, ∀ k ≥ K, |row (R.weights k j) (R.accelerations k j) i| ≤ R.limit j := by
  have h_start := R.durations_pos (R.segment i)
  obtain ⟨N, h_N⟩ := pow_unbounded_of_one_lt
    (R.bound j / R.limit j / R.durations 0 (R.segment i)) (by linarith : 1 < 1 + R.growth)
  obtain ⟨K, h_K⟩ := R.durations_ge_pow h_growth h_frequent N
  refine ⟨K, fun k h_k => (R.rhs_bound k j i).trans ?_⟩
  have h_long : R.bound j / R.limit j ≤ R.durations k (R.segment i) := by
    rw [div_lt_iff₀ h_start] at h_N
    nlinarith [h_K k h_k]
  rw [div_le_iff₀ (R.durations_pos_all k _)]
  rw [div_le_iff₀ h_limit] at h_long
  linarith

/-- ISP's stretching loop stops: some iteration has every knot of every joint
within its limit. -/
theorem terminates (h_growth : 0 < R.growth) (h_limit : ∀ j, 0 < R.limit j) :
    ∃ k, ∀ j i, |R.accelerations k j i| ≤ R.limit j := by
  classical
  -- For each knot, find when it stops violating or its right-hand side fits.
  have h_eventually : ∀ j i, ∃ K, ∀ k ≥ K,
      |R.accelerations k j i| ≤ R.limit j ∨
        |row (R.weights k j) (R.accelerations k j) i| ≤ R.limit j := by
    intro j i
    by_cases h_frequent : ∀ K, ∃ k ≥ K, R.limit j < |R.accelerations k j i|
    · obtain ⟨K, h_K⟩ := R.eventually_rhs_le h_growth (h_limit j) h_frequent
      exact ⟨K, fun k h_k => Or.inr (h_K k h_k)⟩
    · push Not at h_frequent
      obtain ⟨K, h_K⟩ := h_frequent
      exact ⟨K, fun k h_k => Or.inl (h_K k h_k)⟩
  choose K h_K using h_eventually
  let last := Finset.univ.sup fun ji : Fin d × Fin m => K ji.1 ji.2
  refine ⟨last, fun j i => ?_⟩
  have h_after : ∀ j' i', K j' i' ≤ last := fun j' i' =>
    Finset.le_sup (f := fun ji : Fin d × Fin m => K ji.1 ji.2) (Finset.mem_univ (j', i'))
  -- The largest knot acceleration of joint `j` is within the limit.
  obtain ⟨top, -, h_top⟩ := Finset.exists_max_image Finset.univ
    (fun i' => |R.accelerations last j i'|) ⟨i, Finset.mem_univ i⟩
  have h_bound_all : ∀ i', |R.accelerations last j i'| ≤ |R.accelerations last j top| :=
    fun i' => h_top i' (Finset.mem_univ i')
  have h_top_within : |R.accelerations last j top| ≤ R.limit j := by
    rcases h_K j top last (h_after j top) with h_within | h_rhs
    · exact h_within
    · have h_row := two_mul_abs_le_of_bound (R.weights last j) h_bound_all top
      linarith
  exact (h_bound_all i).trans h_top_within

end Run

/-- The right-hand side of an interior row,
`6 (Δq₂ / h₂ - Δq₁ / h₁) / (h₁ + h₂)`, is at most `12 Q / (h_min h)` for
either adjacent duration `h`. -/
theorem abs_rhs_le {first second firstDuration secondDuration Q minimum : ℝ}
    (h_minimum : 0 < minimum) (h_first : minimum ≤ firstDuration)
    (h_second : minimum ≤ secondDuration) (h_first_move : |first| ≤ Q)
    (h_second_move : |second| ≤ Q) :
    |6 * (second / secondDuration - first / firstDuration) / (firstDuration + secondDuration)|
      ≤ 12 * Q / minimum / max firstDuration secondDuration := by
  have h_first_pos : 0 < firstDuration := h_minimum.trans_le h_first
  have h_second_pos : 0 < secondDuration := h_minimum.trans_le h_second
  have h_sum_pos : 0 < firstDuration + secondDuration := by linarith
  have h_Q : 0 ≤ Q := (abs_nonneg _).trans h_first_move
  have h_slopes : |second / secondDuration - first / firstDuration| ≤ 2 * Q / minimum := by
    have h_second_slope : |second / secondDuration| ≤ Q / minimum := by
      rw [abs_div, abs_of_pos h_second_pos]
      exact div_le_div₀ h_Q h_second_move h_minimum h_second
    have h_first_slope : |first / firstDuration| ≤ Q / minimum := by
      rw [abs_div, abs_of_pos h_first_pos]
      exact div_le_div₀ h_Q h_first_move h_minimum h_first
    calc |second / secondDuration - first / firstDuration|
        ≤ |second / secondDuration| + |first / firstDuration| := abs_sub _ _
      _ ≤ 2 * Q / minimum := by rw [mul_div_assoc]; linarith
  have h_max_le : max firstDuration secondDuration ≤ firstDuration + secondDuration :=
    max_le (by linarith) (by linarith)
  have h_max_pos : 0 < max firstDuration secondDuration := lt_max_of_lt_left h_first_pos
  rw [abs_div, abs_mul, abs_of_pos h_sum_pos, abs_of_pos (by norm_num : (0 : ℝ) < 6)]
  calc 6 * |second / secondDuration - first / firstDuration| / (firstDuration + secondDuration)
      ≤ 6 * (2 * Q / minimum) / (firstDuration + secondDuration) := by gcongr
    _ ≤ 6 * (2 * Q / minimum) / max firstDuration secondDuration := by
        gcongr
    _ = 12 * Q / minimum / max firstDuration secondDuration := by ring

end IspTermination

end TimeParam

end
