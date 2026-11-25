module

public import Mathlib
public import TimeParam.Reachability

/-!
# Greedy optimality for polytopic stages with small steps

Kinematic and torque limits make every admissible set a polytope
`{(u, x) | ∀ k, a_k u + b_k x ≤ c_k}`. Theorem 2 of the TOPP-RA paper states
that the greedy forward pass is optimal for small enough steps `Δ`. This file
proves the precise condition behind it:

  every constraint with `a_k > 0` satisfies `2 Δ b_k ≤ a_k`.

Under that condition the largest successor `x + 2 Δ u` cannot shrink when
`x` grows, so `DominatesSuccessors` holds and the greedy pass is optimal.
-/

@[expose] public section

namespace TimeParam

namespace DiscreteTopp

variable (P : DiscreteTopp)

/-- Small steps give successor domination on a polytopic stage. -/
theorem dominatesSuccessors_of_polytope {i : ℕ} (h_stage : i < P.stageCount)
    (h_step : 0 < P.step i) {ι : Type*} (a b c : ι → ℝ)
    (h_polytope : P.admissible i = {p | ∀ k, a k * p.1 + b k * p.2 ≤ c k})
    (h_small_step : ∀ k, 0 < a k → 2 * P.step i * b k ≤ a k) :
    P.DominatesSuccessors i := by
  intro x' x _ h_larger h_le y' ⟨⟨u', h_pair', h_successor'⟩, h_next'⟩
  rw [P.controllable_eq_oneStep h_stage] at h_larger
  obtain ⟨z, ⟨u_z, h_pair_z, h_successor_z⟩, h_next_z⟩ := h_larger
  rcases le_or_gt y' z with h_below | h_above
  · exact ⟨z, ⟨⟨u_z, h_pair_z, h_successor_z⟩, h_next_z⟩, h_below⟩
  -- Reach `y'` from `x` with the control that keeps the successor fixed.
  set u := u' - (x - x') / (2 * P.step i) with h_control
  have h_two_step : 0 < 2 * P.step i := by positivity
  have h_same_successor : y' = x + 2 * P.step i * u := by
    rw [h_successor', h_control]
    field_simp
    ring
  have h_faster : u_z < u := by
    have h_scaled : 2 * P.step i * u_z < 2 * P.step i * u := by linarith
    exact lt_of_mul_lt_mul_left h_scaled h_two_step.le
  rw [h_polytope] at h_pair' h_pair_z
  refine ⟨y', ⟨⟨u, ?_, h_same_successor⟩, h_next'⟩, le_rfl⟩
  rw [h_polytope]
  intro k
  rcases lt_or_ge 0 (a k) with h_positive | h_nonpositive
  · have h_split : a k * u + b k * x =
        a k * u' + b k * x' - (x - x') * (a k - 2 * P.step i * b k) / (2 * P.step i) := by
      rw [h_control]
      field_simp
      ring
    have h_correction : 0 ≤ (x - x') * (a k - 2 * P.step i * b k) / (2 * P.step i) :=
      div_nonneg (mul_nonneg (by linarith) (by linarith [h_small_step k h_positive]))
        h_two_step.le
    have h_original := h_pair' k
    simp only at h_original ⊢
    linarith
  · have h_control_term : a k * u ≤ a k * u_z :=
      mul_le_mul_of_nonpos_left h_faster.le h_nonpositive
    have h_original := h_pair_z k
    simp only at h_original ⊢
    linarith

/-- TOPP-RA is time-optimal when every stage is a polytope whose constraints
satisfy the small-step condition. -/
theorem greedy_travelTime_le_of_polytope {ι : Type*} (a b c : ℕ → ι → ℝ)
    (h_step : ∀ i, 0 < P.step i)
    (h_polytope : ∀ i, P.admissible i = {p | ∀ k, a i k * p.1 + b i k * p.2 ≤ c i k})
    (h_small_step : ∀ i k, 0 < a i k → 2 * P.step i * b i k ≤ a i k)
    {g x : ℕ → ℝ} (h_greedy : P.IsGreedy g) (h_admissible : P.IsAdmissibleFrom 0 x)
    (h_start : x 0 = g 0)
    (h_domain : (fun j : Fin (P.stageCount + 1) => x j) ∈ gridDomain P.stageCount) :
    travelTime P.stageCount (fun i => P.step i) (fun j => g j) ≤
      travelTime P.stageCount (fun i => P.step i) (fun j => x j) :=
  P.greedy_travelTime_le
    (fun i h_stage => P.dominatesSuccessors_of_polytope h_stage (h_step i) (a i) (b i) (c i)
      (h_polytope i) (h_small_step i))
    (fun i => (h_step i).le) h_greedy h_admissible h_start h_domain

end DiscreteTopp

end TimeParam

end
