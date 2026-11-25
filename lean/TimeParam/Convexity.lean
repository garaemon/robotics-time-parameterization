module

public import Mathlib

/-!
# Convexity of the travel time in the squared speeds

Verscheure et al. (2009) parameterize the path by the squared path speeds
`x_i = ṡ²` on a grid. The total travel time

  `T(x) = ∑ i, 2 Δ_i / (√x_i + √x_{i+1})`

is convex in `x`. Every kinematic constraint is linear in `x` and the path
accelerations, so time-optimal path parameterization is a convex program.
`src/timeparam/algorithms/convex.py` solves that program.

The domain requires at least one positive speed per interval. At `x_i =
x_{i+1} = 0` the interval never ends, and the solver sees `+∞` there.
-/

@[expose] public section

namespace TimeParam

open Real

/-- Squared speeds at the two ends of one interval that let the path move. -/
def speedDomain : Set (ℝ × ℝ) := {p | 0 ≤ p.1 ∧ 0 ≤ p.2 ∧ 0 < p.1 + p.2}

/-- Travel time of an interval of length `Δ` with squared end speeds `p`. -/
noncomputable def intervalTime (Δ : ℝ) (p : ℝ × ℝ) : ℝ :=
  2 * Δ / (√p.1 + √p.2)

theorem convex_speedDomain : Convex ℝ speedDomain := by
  intro p hp q hq a b ha hb hab
  obtain ⟨hp₁, hp₂, hp_sum⟩ := hp
  obtain ⟨hq₁, hq₂, hq_sum⟩ := hq
  refine ⟨?_, ?_, ?_⟩
  · simp only [Prod.fst_add, Prod.smul_fst, smul_eq_mul]
    positivity
  · simp only [Prod.snd_add, Prod.smul_snd, smul_eq_mul]
    positivity
  · simp only [Prod.fst_add, Prod.smul_fst, Prod.snd_add, Prod.smul_snd, smul_eq_mul]
    rcases ha.eq_or_lt with ha_zero | ha_pos
    · subst ha_zero
      have hb_one : b = 1 := by linarith
      subst hb_one
      linarith
    · nlinarith [mul_pos ha_pos hp_sum, mul_nonneg hb hq_sum.le]

/-- The sum of the end speeds of an interval in the domain is positive. -/
theorem speed_sum_pos {p : ℝ × ℝ} (hp : p ∈ speedDomain) : 0 < √p.1 + √p.2 := by
  obtain ⟨hp₁, hp₂, hp_sum⟩ := hp
  rcases hp₁.eq_or_lt with h_zero | h_pos
  · have h_second : 0 < p.2 := by linarith
    exact add_pos_of_nonneg_of_pos (sqrt_nonneg _) (sqrt_pos.mpr h_second)
  · exact add_pos_of_pos_of_nonneg (sqrt_pos.mpr h_pos) (sqrt_nonneg _)

/-- The end speed sum `√p.1 + √p.2` is concave, which drives the convexity of
the travel time. -/
theorem speed_sum_concave {p q : ℝ × ℝ} (hp : p ∈ speedDomain) (hq : q ∈ speedDomain)
    {a b : ℝ} (ha : 0 ≤ a) (hb : 0 ≤ b) (hab : a + b = 1) :
    a * (√p.1 + √p.2) + b * (√q.1 + √q.2) ≤
      √(a * p.1 + b * q.1) + √(a * p.2 + b * q.2) := by
  have h_first := strictConcaveOn_sqrt.concaveOn.2
    (Set.mem_Ici.mpr hp.1) (Set.mem_Ici.mpr hq.1) ha hb hab
  have h_second := strictConcaveOn_sqrt.concaveOn.2
    (Set.mem_Ici.mpr hp.2.1) (Set.mem_Ici.mpr hq.2.1) ha hb hab
  simp only [smul_eq_mul] at h_first h_second
  linarith

theorem convexOn_intervalTime {Δ : ℝ} (h_length : 0 ≤ Δ) :
    ConvexOn ℝ speedDomain (intervalTime Δ) := by
  refine ⟨convex_speedDomain, fun p hp q hq a b ha hb hab => ?_⟩
  have hp_speed := speed_sum_pos hp
  have hq_speed := speed_sum_pos hq
  have h_mixed_speed : 0 < a * (√p.1 + √p.2) + b * (√q.1 + √q.2) := by
    rcases ha.eq_or_lt with ha_zero | ha_pos
    · subst ha_zero
      have hb_one : b = 1 := by linarith
      subst hb_one
      linarith
    · nlinarith [mul_pos ha_pos hp_speed, mul_nonneg hb hq_speed.le]
  have h_concave := speed_sum_concave hp hq ha hb hab
  have h_inverse := (convexOn_zpow (𝕜 := ℝ) (-1)).2
    (Set.mem_Ioi.mpr hp_speed) (Set.mem_Ioi.mpr hq_speed) ha hb hab
  simp only [zpow_neg_one, smul_eq_mul] at h_inverse
  simp only [intervalTime, Prod.fst_add, Prod.smul_fst, Prod.snd_add, Prod.smul_snd,
    smul_eq_mul]
  have h_mixed_inverse :
      (√(a * p.1 + b * q.1) + √(a * p.2 + b * q.2))⁻¹ ≤
        a * (√p.1 + √p.2)⁻¹ + b * (√q.1 + √q.2)⁻¹ :=
    (inv_anti₀ h_mixed_speed h_concave).trans h_inverse
  have h_scaled := mul_le_mul_of_nonneg_left h_mixed_inverse
    (mul_nonneg zero_le_two h_length)
  simp only [div_eq_mul_inv]
  linarith

/-- Squared speeds on a grid of `n` intervals where every interval moves. -/
def gridDomain (n : ℕ) : Set (Fin (n + 1) → ℝ) :=
  {x | ∀ i : Fin n, (x i.castSucc, x i.succ) ∈ speedDomain}

/-- Squared end speeds of interval `i`, as a linear map of the grid speeds. -/
def intervalEnds (n : ℕ) (i : Fin n) : (Fin (n + 1) → ℝ) →ₗ[ℝ] ℝ × ℝ :=
  (LinearMap.proj i.castSucc).prod (LinearMap.proj i.succ)

theorem convex_gridDomain (n : ℕ) : Convex ℝ (gridDomain n) := by
  have h_intersection : gridDomain n = ⋂ i, intervalEnds n i ⁻¹' speedDomain := by
    ext x
    simp [gridDomain, intervalEnds]
  rw [h_intersection]
  exact convex_iInter fun i => convex_speedDomain.linear_preimage (intervalEnds n i)

/-- Total travel time over a grid with interval lengths `steps`. -/
noncomputable def travelTime (n : ℕ) (steps : Fin n → ℝ)
    (x : Fin (n + 1) → ℝ) : ℝ :=
  ∑ i, intervalTime (steps i) (x i.castSucc, x i.succ)

theorem convexOn_travelTime {n : ℕ} {steps : Fin n → ℝ}
    (h_steps : ∀ i, 0 ≤ steps i) :
    ConvexOn ℝ (gridDomain n) (travelTime n steps) := by
  have h_terms : travelTime n steps = ∑ i, intervalTime (steps i) ∘ intervalEnds n i := by
    funext x
    simp [travelTime, Finset.sum_apply, intervalEnds]
  rw [h_terms]
  refine Finset.sum_induction _ (ConvexOn ℝ (gridDomain n)) (fun _ _ hf hg => hf.add hg)
    (convexOn_const 0 (convex_gridDomain n)) fun i _ => ?_
  refine ((convexOn_intervalTime (h_steps i)).comp_linearMap (intervalEnds n i)).subset
    (fun x hx => ?_) (convex_gridDomain n)
  simpa [intervalEnds] using hx i

end TimeParam

end
