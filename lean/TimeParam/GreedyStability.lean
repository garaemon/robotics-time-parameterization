module

public import Mathlib
public import TimeParam.Reachability

/-!
# How far the greedy pass can fall behind

Theorem 3 of the TOPP-RA paper states that near a zero-inertia point the
greedy forward pass loses only `O(Δ)` of travel time. Its proof argues in the
limit `Δ → 0`. This file proves a discrete error-propagation bound with every
assumption explicit:

* `ApproxDominates i c ε`: at stage `i`, a controllable successor of `x'` is
  at most `c (x' - x)⁺ + ε` above the greedy successor of `x`. Lemma 1 of the
  paper is the case `c = 0, ε = 0` for `x' ≤ x`. Away from zero-inertia
  points the paper's Theorem 2 gives `ε = 0`.
* `greedy_near_dominates`: then every admissible profile stays within `E_j`
  of the greedy one, where `E₀ = 0` and `E_{j+1} = c_j E_j + ε_j`.
* `approxDominates_of_top`: a largest-successor map that is monotone up to
  `c (x' - x)⁺ + ε` gives `ApproxDominates`.
* `error_le_exp`: with `c_j ≤ 1 + K Δ_j`, the error is at most
  `exp (K ∑ Δ) ∑ ε`. Monotonicity fails only on the few stages next to a
  zero-inertia point, so `∑ ε ≤ l ε_max`.
* `greedy_travelTime_le_add`: the travel time exceeds the optimum by at most
  `∑ 2 Δ_j (E_j + E_{j+1}) / m³` when the profile keeps `x ≥ m² + E` wherever
  the error is positive.

The bound is `O(Δ)` only when both `∑ ε = O(Δ)` and `c_j ≤ 1 + K Δ_j` hold.
Next to a zero-inertia point the gain condition can fail: a constraint with
a small positive `a` and a negative `b` gives the largest successor a slope
of `1 + 2 Δ |b| / a`. The paper avoids error propagation there with a strip
argument (its Lemmas 3 to 5), which this file does not formalize.
-/

@[expose] public section

namespace TimeParam

namespace DiscreteTopp

variable (P : DiscreteTopp)

/-- Successors of `x'` exceed the greedy successor of `x` by at most
`c (x' - x)⁺ + ε`. -/
def ApproxDominates (i : ℕ) (c ε : ℝ) : Prop :=
  ∀ x' x, x' ∈ P.controllable i → x ∈ P.controllable i →
    ∀ y' ∈ P.reach i x' ∩ P.controllable (i + 1), ∀ y,
      IsGreatest (P.reach i x ∩ P.controllable (i + 1)) y →
        y' ≤ y + c * max (x' - x) 0 + ε

/-- Every admissible profile stays within the accumulated error of the
greedy profile. -/
theorem greedy_near_dominates {c ε error : ℕ → ℝ}
    (h_approx : ∀ i < P.stageCount, P.ApproxDominates i (c i) (ε i))
    (h_gain : ∀ i, 0 ≤ c i) (h_error_start : 0 ≤ error 0)
    (h_error_step : ∀ i, error (i + 1) = c i * error i + ε i) (h_slack : ∀ i, 0 ≤ ε i)
    {g x : ℕ → ℝ} (h_greedy : P.IsGreedy g) (h_greedy_start : g 0 ∈ P.controllable 0)
    (h_admissible : P.IsAdmissibleFrom 0 x) (h_start : x 0 ≤ g 0 + error 0) {j : ℕ}
    (h_end : j ≤ P.stageCount) : x j ≤ g j + error j ∧ 0 ≤ error j := by
  induction j with
  | zero => exact ⟨h_start, h_error_start⟩
  | succ j h_inner =>
    have h_stage : j < P.stageCount := by omega
    obtain ⟨h_previous, h_error_nonneg⟩ := h_inner h_stage.le
    have h_next := h_approx j h_stage (x j) (g j)
      (P.mem_controllable_of_admissible h_admissible (Nat.zero_le _) h_stage.le)
      (P.greedy_mem_controllable h_greedy h_greedy_start h_stage.le) (x (j + 1))
      ⟨h_admissible.1 j (Nat.zero_le _) h_stage,
        P.mem_controllable_of_admissible h_admissible (Nat.zero_le _) h_end⟩
      (g (j + 1)) (h_greedy j h_stage)
    have h_gap : max (x j - g j) 0 ≤ error j := max_le (by linarith) h_error_nonneg
    have h_scaled := mul_le_mul_of_nonneg_left h_gap (h_gain j)
    refine ⟨?_, ?_⟩
    · rw [h_error_step]
      linarith
    · rw [h_error_step]
      exact add_nonneg (mul_nonneg (h_gain j) h_error_nonneg) (h_slack j)

/-- A largest-successor map that is monotone up to `c (x' - x)⁺ + ε` gives
approximate domination. -/
theorem approxDominates_of_top {i : ℕ} (h_admissible : Convex ℝ (P.admissible i))
    (h_next_convex : Convex ℝ (P.controllable (i + 1))) (top : ℝ → ℝ) {c ε : ℝ}
    (h_gain : 0 ≤ c) (h_slack : 0 ≤ ε)
    (h_top : ∀ x ∈ P.controllable i, IsGreatest (P.reach i x) (top x))
    (h_almost_monotone : ∀ x' x, x' ∈ P.controllable i → x ∈ P.controllable i →
      top x' ≤ top x + c * max (x' - x) 0 + ε) :
    P.ApproxDominates i c ε := by
  intro x' x h_smaller h_larger y' ⟨h_reach', h_next'⟩ y h_greatest
  by_contra h_far
  push Not at h_far
  -- The point `z` lies between `y` and `top x`, so it is a better successor of `x`.
  set z := y' - c * max (x' - x) 0 - ε with h_z
  have h_shift : 0 ≤ c * max (x' - x) 0 + ε :=
    add_nonneg (mul_nonneg h_gain (le_max_right _ _)) h_slack
  have h_above : y < z := by rw [h_z]; linarith
  have h_below_top : z ≤ top x := by
    have := (h_top x' h_smaller).2 h_reach'
    have := h_almost_monotone x' x h_smaller h_larger
    rw [h_z]
    linarith
  have h_reach_z : z ∈ P.reach i x :=
    (convex_iff_ordConnected.mp (P.convex_reach h_admissible x)).out h_greatest.1.1
      (h_top x h_larger).1 ⟨h_above.le, h_below_top⟩
  have h_next_z : z ∈ P.controllable (i + 1) :=
    (convex_iff_ordConnected.mp h_next_convex).out h_greatest.1.2 h_next'
      ⟨h_above.le, by rw [h_z]; linarith⟩
  exact absurd (h_greatest.2 ⟨h_reach_z, h_next_z⟩) (not_le.mpr h_above)

/-- The accumulated error is at most the product of the gains times the sum
of the slacks. -/
theorem error_le_prod_mul_sum {c ε error : ℕ → ℝ} (h_slack : ∀ i, 0 ≤ ε i)
    (h_error_start : error 0 = 0) (h_error_step : ∀ i, error (i + 1) = c i * error i + ε i)
    (h_gain : ∀ i, 0 ≤ c i) (j : ℕ) :
    error j ≤ (∏ i ∈ Finset.range j, max 1 (c i)) * ∑ i ∈ Finset.range j, ε i ∧
      0 ≤ error j := by
  induction j with
  | zero => simp [h_error_start]
  | succ j h_inner =>
    obtain ⟨h_previous, h_nonneg⟩ := h_inner
    have h_product_ge_one : 1 ≤ ∏ i ∈ Finset.range j, max 1 (c i) :=
      Finset.one_le_prod₀ fun i _ => le_max_left _ _
    have h_sum_nonneg : 0 ≤ ∑ i ∈ Finset.range j, ε i :=
      Finset.sum_nonneg fun i _ => h_slack i
    rw [Finset.prod_range_succ, Finset.sum_range_succ, h_error_step]
    refine ⟨?_, add_nonneg (mul_nonneg (h_gain j) h_nonneg) (h_slack j)⟩
    have h_gain_le : c j * error j ≤ max 1 (c j) * error j :=
      mul_le_mul_of_nonneg_right (le_max_right _ _) h_nonneg
    have h_scaled := mul_le_mul_of_nonneg_left h_previous (le_trans zero_le_one (le_max_left 1 (c j)))
    have h_new_product_ge_one : 1 ≤ (∏ i ∈ Finset.range j, max 1 (c i)) * max 1 (c j) :=
      one_le_mul_of_one_le_of_one_le h_product_ge_one (le_max_left _ _)
    nlinarith [h_slack j]

/-- With gains `c_j ≤ 1 + K Δ_j`, the error is at most
`exp (K ∑ Δ) ∑ ε`. -/
theorem error_le_exp {c ε error steps : ℕ → ℝ} {K : ℝ} (h_K : 0 ≤ K)
    (h_steps : ∀ i, 0 ≤ steps i) (h_slack : ∀ i, 0 ≤ ε i) (h_error_start : error 0 = 0)
    (h_error_step : ∀ i, error (i + 1) = c i * error i + ε i) (h_gain : ∀ i, 0 ≤ c i)
    (h_gain_le : ∀ i, c i ≤ 1 + K * steps i) (j : ℕ) :
    error j ≤ Real.exp (K * ∑ i ∈ Finset.range j, steps i) * ∑ i ∈ Finset.range j, ε i := by
  obtain ⟨h_bound, -⟩ := error_le_prod_mul_sum h_slack h_error_start h_error_step h_gain j
  refine h_bound.trans (mul_le_mul_of_nonneg_right ?_
    (Finset.sum_nonneg fun i _ => h_slack i))
  rw [Finset.mul_sum, Real.exp_sum]
  refine Finset.prod_le_prod₀ (fun i _ => le_trans zero_le_one (le_max_left _ _)) fun i _ => ?_
  refine max_le (Real.one_le_exp (mul_nonneg h_K (h_steps i))) ?_
  exact (h_gain_le i).trans (by linarith [Real.add_one_le_exp (K * steps i)])

/-- A squared speed at most `error` above `g` has a speed at most `error / m`
above `√g`, as long as it keeps the margin `x ≥ m² + error`. -/
theorem sqrt_le_sqrt_add {x g error m : ℝ} (h_m : 0 < m) (h_error : 0 ≤ error)
    (h_close : x ≤ g + error) (h_margin : error = 0 ∨ m ^ 2 + error ≤ x) :
    √x ≤ √g + error / m := by
  rcases h_margin with h_zero | h_margin
  · rw [h_zero, add_zero] at h_close
    rw [h_zero, zero_div, add_zero]
    exact Real.sqrt_le_sqrt h_close
  · have h_x : m ^ 2 ≤ x := by linarith
    have h_g : m ^ 2 ≤ g := by linarith
    have h_root_x : m ≤ √x := Real.le_sqrt_of_sq_le h_x
    have h_root_g : m ≤ √g := Real.le_sqrt_of_sq_le h_g
    rw [← sub_le_iff_le_add', le_div_iff₀ h_m]
    rcases le_or_gt √x √g with h_slower | h_faster
    · nlinarith
    · -- `(√x - √g) m ≤ (√x - √g) (√x + √g) = x - g ≤ error`.
      have h_scaled : (√x - √g) * m ≤ (√x - √g) * (√x + √g) :=
        mul_le_mul_of_nonneg_left (by linarith) (by linarith)
      have h_difference : (√x - √g) * (√x + √g) = x - g := by
        have h_squares : (√x - √g) * (√x + √g) = √x ^ 2 - √g ^ 2 := by ring
        rw [h_squares, Real.sq_sqrt (by nlinarith), Real.sq_sqrt (by nlinarith)]
      linarith

/-- The greedy travel time exceeds the travel time of `x` by at most
`∑ 2 Δ_j (E_j + E_{j+1}) / m³`. -/
theorem greedy_travelTime_le_add {n : ℕ} {steps : Fin n → ℝ} (h_steps : ∀ i, 0 ≤ steps i)
    {g x error : Fin (n + 1) → ℝ} {m : ℝ} (h_m : 0 < m) (h_close : ∀ j, x j ≤ g j + error j)
    (h_error : ∀ j, 0 ≤ error j) (h_margin : ∀ j, error j = 0 ∨ m ^ 2 + error j ≤ x j)
    (h_domain : x ∈ gridDomain n) :
    travelTime n steps g ≤
      travelTime n steps x + ∑ i, 2 * steps i * (error i.castSucc + error i.succ) / m ^ 3 := by
  unfold travelTime intervalTime
  rw [← Finset.sum_add_distrib]
  refine Finset.sum_le_sum fun i _ => ?_
  set first := i.castSucc
  set second := i.succ
  set greedySum := √(g first) + √(g second)
  set speedSum := √(x first) + √(x second)
  have h_speed_pos : 0 < speedSum := speed_sum_pos (h_domain i)
  have h_first := sqrt_le_sqrt_add h_m (h_error first) (h_close first) (h_margin first)
  have h_second := sqrt_le_sqrt_add h_m (h_error second) (h_close second) (h_margin second)
  have h_gap : speedSum - greedySum ≤ (error first + error second) / m := by
    rw [add_div]
    linarith
  have h_step := h_steps i
  have h_extra_nonneg : 0 ≤ 2 * steps i * (error first + error second) / m ^ 3 := by
    have := h_error first
    have := h_error second
    positivity
  by_cases h_exact : error first = 0 ∧ error second = 0
  · -- Without error the greedy speeds are at least as high.
    rw [h_exact.1, h_exact.2, zero_add, zero_div] at h_gap
    have h_greedy_pos : 0 < greedySum := by linarith
    have h_le : 2 * steps i / greedySum ≤ 2 * steps i / speedSum :=
      div_le_div_of_nonneg_left (by positivity) h_speed_pos (by linarith)
    linarith
  · -- With error at one end, that end keeps both speeds above `m`.
    have h_large : m ≤ speedSum ∧ m ≤ greedySum := by
      have h_end : m ^ 2 + error first ≤ x first ∨ m ^ 2 + error second ≤ x second := by
        rcases not_and_or.mp h_exact with h_first_error | h_second_error
        · exact Or.inl ((h_margin first).resolve_left h_first_error)
        · exact Or.inr ((h_margin second).resolve_left h_second_error)
      have h_roots_nonneg := And.intro (Real.sqrt_nonneg (g first)) (Real.sqrt_nonneg (g second))
      have h_speeds_nonneg := And.intro (Real.sqrt_nonneg (x first)) (Real.sqrt_nonneg (x second))
      rcases h_end with h_end | h_end
      · have h_x : m ≤ √(x first) := Real.le_sqrt_of_sq_le (by linarith [h_error first])
        have h_g : m ≤ √(g first) :=
          Real.le_sqrt_of_sq_le (by linarith [h_close first, h_error first])
        exact ⟨by linarith, by linarith⟩
      · have h_x : m ≤ √(x second) := Real.le_sqrt_of_sq_le (by linarith [h_error second])
        have h_g : m ≤ √(g second) :=
          Real.le_sqrt_of_sq_le (by linarith [h_close second, h_error second])
        exact ⟨by linarith, by linarith⟩
    have h_greedy_pos : 0 < greedySum := lt_of_lt_of_le h_m h_large.2
    have h_split : 2 * steps i / greedySum =
        2 * steps i / speedSum + 2 * steps i * (speedSum - greedySum) / (greedySum * speedSum) := by
      field_simp
      ring
    have h_product : m ^ 2 ≤ greedySum * speedSum := by nlinarith [h_large.1, h_large.2]
    have h_correction : 2 * steps i * (speedSum - greedySum) / (greedySum * speedSum) ≤
        2 * steps i * (error first + error second) / m ^ 3 := by
      rcases le_or_gt (speedSum - greedySum) 0 with h_faster | h_slower
      · have : 2 * steps i * (speedSum - greedySum) / (greedySum * speedSum) ≤ 0 :=
          div_nonpos_of_nonpos_of_nonneg (mul_nonpos_of_nonneg_of_nonpos (by positivity) h_faster)
            (by positivity)
        linarith
      · calc 2 * steps i * (speedSum - greedySum) / (greedySum * speedSum)
            ≤ 2 * steps i * ((error first + error second) / m) / (greedySum * speedSum) := by
              gcongr
          _ ≤ 2 * steps i * ((error first + error second) / m) / m ^ 2 := by
              have := h_error first
              have := h_error second
              gcongr
          _ = 2 * steps i * (error first + error second) / m ^ 3 := by
              field_simp
    linarith

/-- When the greedy pass dominates up to gains `c_j ≤ 1 + K Δ_j` and slacks
`ε_j`, it loses at most `4 L exp (K L) ∑ ε / m³` of travel time against any
admissible profile that keeps the margin `x ≥ m² + E`, where `L = ∑ Δ`. -/
theorem greedy_loss_le {c ε error : ℕ → ℝ} {K m : ℝ} (h_K : 0 ≤ K) (h_m : 0 < m)
    (h_approx : ∀ i < P.stageCount, P.ApproxDominates i (c i) (ε i))
    (h_gain : ∀ i, 0 ≤ c i) (h_gain_le : ∀ i, c i ≤ 1 + K * P.step i)
    (h_slack : ∀ i, 0 ≤ ε i) (h_error_start : error 0 = 0)
    (h_error_step : ∀ i, error (i + 1) = c i * error i + ε i) (h_steps : ∀ i, 0 ≤ P.step i)
    {g x : ℕ → ℝ} (h_greedy : P.IsGreedy g) (h_admissible : P.IsAdmissibleFrom 0 x)
    (h_start : x 0 = g 0)
    (h_margin : ∀ j ≤ P.stageCount, error j = 0 ∨ m ^ 2 + error j ≤ x j)
    (h_domain : (fun j : Fin (P.stageCount + 1) => x j) ∈ gridDomain P.stageCount) :
    travelTime P.stageCount (fun i => P.step i) (fun j => g j) ≤
      travelTime P.stageCount (fun i => P.step i) (fun j => x j) +
        4 * (∑ i ∈ Finset.range P.stageCount, P.step i) *
          Real.exp (K * ∑ i ∈ Finset.range P.stageCount, P.step i) *
          (∑ i ∈ Finset.range P.stageCount, ε i) / m ^ 3 := by
  set length := ∑ i ∈ Finset.range P.stageCount, P.step i
  set slack := ∑ i ∈ Finset.range P.stageCount, ε i
  have h_greedy_start : g 0 ∈ P.controllable 0 := by
    rw [← h_start]
    exact P.mem_controllable_of_admissible h_admissible le_rfl (Nat.zero_le _)
  have h_close : ∀ j ≤ P.stageCount, x j ≤ g j + error j ∧ 0 ≤ error j := fun j h_j =>
    P.greedy_near_dominates h_approx h_gain (by rw [h_error_start]) h_error_step h_slack
      h_greedy h_greedy_start h_admissible (by rw [h_start, h_error_start, add_zero]) h_j
  -- Every error is at most `exp (K L) ∑ ε`, since partial sums only grow.
  have h_error_le : ∀ j ≤ P.stageCount, error j ≤ Real.exp (K * length) * slack := by
    intro j h_j
    refine (error_le_exp h_K h_steps h_slack h_error_start h_error_step h_gain h_gain_le j).trans ?_
    have h_steps_le : ∑ i ∈ Finset.range j, P.step i ≤ length :=
      Finset.sum_le_sum_of_subset_of_nonneg (Finset.range_subset_range.mpr h_j)
        fun i _ _ => h_steps i
    have h_slack_le : ∑ i ∈ Finset.range j, ε i ≤ slack :=
      Finset.sum_le_sum_of_subset_of_nonneg (Finset.range_subset_range.mpr h_j)
        fun i _ _ => h_slack i
    exact mul_le_mul (Real.exp_le_exp.mpr (mul_le_mul_of_nonneg_left h_steps_le h_K)) h_slack_le
      (Finset.sum_nonneg fun i _ => h_slack i) (Real.exp_pos _).le
  have h_time := greedy_travelTime_le_add (n := P.stageCount) (steps := fun i => P.step i)
    (g := fun j => g j) (x := fun j => x j) (error := fun j => error j)
    (fun i => h_steps i) h_m (fun j => (h_close j (Nat.lt_succ_iff.mp j.isLt)).1)
    (fun j => (h_close j (Nat.lt_succ_iff.mp j.isLt)).2)
    (fun j => h_margin j (Nat.lt_succ_iff.mp j.isLt)) h_domain
  refine h_time.trans (add_le_add le_rfl ?_)
  -- Bound each interval's term by `4 Δ_i exp (K L) ∑ ε / m³`.
  have h_bound := Real.exp_pos (K * length)
  calc ∑ i : Fin P.stageCount, 2 * P.step i * (error i.castSucc + error i.succ) / m ^ 3
      ≤ ∑ i : Fin P.stageCount, 4 * P.step i * (Real.exp (K * length) * slack) / m ^ 3 := by
        refine Finset.sum_le_sum fun i _ => ?_
        have h_first := h_error_le i.castSucc (Nat.le_of_lt i.isLt)
        have h_second := h_error_le i.succ i.isLt
        have h_sum : error i.castSucc + error i.succ ≤ 2 * (Real.exp (K * length) * slack) := by
          linarith
        have h_scaled := mul_le_mul_of_nonneg_left h_sum (mul_nonneg zero_le_two (h_steps i))
        calc 2 * P.step i * (error i.castSucc + error i.succ) / m ^ 3
            ≤ 2 * P.step i * (2 * (Real.exp (K * length) * slack)) / m ^ 3 :=
              div_le_div_of_nonneg_right h_scaled (by positivity)
          _ = 4 * P.step i * (Real.exp (K * length) * slack) / m ^ 3 := by ring
    _ = 4 * length * Real.exp (K * length) * slack / m ^ 3 := by
        rw [← Finset.sum_div, ← Finset.sum_mul, ← Finset.mul_sum,
          Fin.sum_univ_eq_sum_range (fun i => P.step i)]
        ring

end DiscreteTopp

end TimeParam

end
