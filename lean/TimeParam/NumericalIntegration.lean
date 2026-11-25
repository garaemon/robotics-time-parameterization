module

public import Mathlib
public import TimeParam.Reachability

/-!
# The lower envelope of numerical integration

Numerical integration (Bobrow et al., 1985) integrates forward with the
largest acceleration and backward with the largest deceleration, and takes
the lower envelope of the curves together with the maximum velocity curve
(MVC). `integrate_optimal_profile` in
`src/timeparam/algorithms/numerical_integration.py` starts such curves from
every MVC point and takes their minimum.

This file proves the principle in the setting where the acceleration bound
does not depend on the state:

* The grid has stages `0, …, N`. One step may change the squared speed `x` by
  at most `D = 2 Δ a`.
* `cap i` is the MVC at stage `i`. Rest-to-rest motion sets `cap 0 = 0` and
  `cap N = 0`.
* The curve started from the MVC point `j` is `cap j + D |i - j|`: it rises
  with full acceleration after `j` and, integrated backward, with full
  deceleration before `j`.

The lower envelope `envelope i = min_j (cap j + D |i - j|)` is feasible and
dominates every feasible profile, so it has the least travel time.
-/

@[expose] public section

namespace TimeParam

namespace NumericalIntegration

/-- A profile of squared speeds under the MVC whose steps change by at most
`D`. -/
def IsFeasible (N : ℕ) (D : ℝ) (cap x : ℕ → ℝ) : Prop :=
  (∀ i ≤ N, 0 ≤ x i ∧ x i ≤ cap i) ∧ ∀ i < N, |x (i + 1) - x i| ≤ D

/-- The curve integrated from the MVC point `j`, evaluated at stage `i`. -/
noncomputable def curveFrom (D : ℝ) (cap : ℕ → ℝ) (j i : ℕ) : ℝ :=
  cap j + D * |(i : ℝ) - j|

/-- The lower envelope of the curves from every MVC point. -/
noncomputable def envelope (N : ℕ) (D : ℝ) (cap : ℕ → ℝ) (i : ℕ) : ℝ :=
  (Finset.range (N + 1)).inf' Finset.nonempty_range_add_one fun j => curveFrom D cap j i

variable {N : ℕ} {D : ℝ} {cap x : ℕ → ℝ}

/-- A feasible profile changes by at most `D` per stage. -/
theorem le_add_of_feasible (h_feasible : IsFeasible N D cap x) {i j : ℕ}
    (h_i : i ≤ N) (h_j : j ≤ N) : x i ≤ x j + D * |(i : ℝ) - j| := by
  have h_apart : ∀ a b : ℕ, a ≤ b → b ≤ N → |x b - x a| ≤ D * ((b : ℝ) - a) := by
    intro a b h_order h_end
    induction b, h_order using Nat.le_induction with
    | base => simp
    | succ b h_order h_inner =>
      have h_step := h_feasible.2 b (by omega)
      have h_previous := h_inner (by omega)
      calc |x (b + 1) - x a| ≤ |x (b + 1) - x b| + |x b - x a| := abs_sub_le _ _ _
        _ ≤ D + D * ((b : ℝ) - a) := add_le_add h_step h_previous
        _ = D * (((b + 1 : ℕ) : ℝ) - a) := by push_cast; ring
  rcases le_total i j with h_order | h_order
  · have h_bound := h_apart i j h_order h_j
    rw [abs_sub_comm] at h_bound
    rw [abs_sub_comm, abs_of_nonneg (by simpa using h_order)]
    linarith [le_abs_self (x i - x j)]
  · have h_bound := h_apart j i h_order h_i
    rw [abs_of_nonneg (by simpa using h_order)]
    linarith [le_abs_self (x i - x j)]

/-- Every feasible profile lies under the lower envelope. -/
theorem le_envelope (h_feasible : IsFeasible N D cap x) {i : ℕ} (h_i : i ≤ N) :
    x i ≤ envelope N D cap i := by
  refine Finset.le_inf' _ _ fun j h_j => ?_
  have h_j' : j ≤ N := Nat.lt_succ_iff.mp (Finset.mem_range.mp h_j)
  exact (le_add_of_feasible h_feasible h_i h_j').trans
    (by unfold curveFrom; linarith [(h_feasible.1 j h_j').2])

theorem envelope_le_cap {i : ℕ} (h_i : i ≤ N) : envelope N D cap i ≤ cap i :=
  (Finset.inf'_le _ (Finset.mem_range.mpr (Nat.lt_succ_of_le h_i))).trans
    (by simp [curveFrom])

theorem envelope_nonneg (h_D : 0 ≤ D) (h_cap : ∀ j ≤ N, 0 ≤ cap j) (i : ℕ) :
    0 ≤ envelope N D cap i :=
  Finset.le_inf' _ _ fun j h_j =>
    add_nonneg (h_cap j (Nat.lt_succ_iff.mp (Finset.mem_range.mp h_j)))
      (mul_nonneg h_D (abs_nonneg _))

/-- Moving one stage changes every curve, and so the envelope, by at most
`D`. -/
theorem envelope_succ_le (h_D : 0 ≤ D) (i k : ℕ) (h_neighbor : k = i + 1 ∨ i = k + 1) :
    envelope N D cap k ≤ envelope N D cap i + D := by
  rw [← sub_le_iff_le_add]
  refine Finset.le_inf' _ _ fun j h_j => ?_
  rw [sub_le_iff_le_add]
  refine (Finset.inf'_le _ h_j).trans ?_
  unfold curveFrom
  have h_distance : |(k : ℝ) - j| ≤ |(i : ℝ) - j| + 1 := by
    rcases h_neighbor with h_next | h_previous
    · subst h_next
      push_cast
      calc |(i : ℝ) + 1 - j| = |((i : ℝ) - j) + 1| := by ring_nf
        _ ≤ |(i : ℝ) - j| + |(1 : ℝ)| := abs_add_le _ _
        _ = |(i : ℝ) - j| + 1 := by simp
    · subst h_previous
      push_cast
      calc |(k : ℝ) - j| = |((k : ℝ) + 1 - j) + (-1)| := by ring_nf
        _ ≤ |(k : ℝ) + 1 - j| + |(-1 : ℝ)| := abs_add_le _ _
        _ = |(k : ℝ) + 1 - j| + 1 := by simp
  nlinarith [mul_le_mul_of_nonneg_left h_distance h_D]

/-- The lower envelope is itself feasible. -/
theorem envelope_feasible (h_D : 0 ≤ D) (h_cap : ∀ j ≤ N, 0 ≤ cap j) :
    IsFeasible N D cap (envelope N D cap) := by
  refine ⟨fun i h_i => ⟨envelope_nonneg h_D h_cap i, envelope_le_cap h_i⟩, fun i _ => ?_⟩
  rw [abs_sub_le_iff]
  constructor
  · linarith [envelope_succ_le (N := N) (cap := cap) h_D i (i + 1) (Or.inl rfl)]
  · linarith [envelope_succ_le (N := N) (cap := cap) h_D (i + 1) i (Or.inr rfl)]

/-- The lower envelope has the least travel time among feasible profiles. -/
theorem envelope_travelTime_le {steps : Fin N → ℝ}
    (h_steps : ∀ i, 0 ≤ steps i) (h_feasible : IsFeasible N D cap x)
    (h_domain : (fun j : Fin (N + 1) => x j) ∈ gridDomain N) :
    travelTime N steps (fun j => envelope N D cap j) ≤
      travelTime N steps (fun j => x j) :=
  DiscreteTopp.travelTime_le_of_le h_steps h_domain fun j =>
    le_envelope h_feasible (Nat.lt_succ_iff.mp j.isLt)

end NumericalIntegration

end TimeParam

end
