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

/-! ### State-dependent acceleration bounds

The admissible accelerations of TOPP depend on the state. One step from `x`
then reaches at most `U_i(x)` with full acceleration and at least `L_i(x)`
with full deceleration. Backward integration needs the largest predecessor
`B_i(y)` that can still decelerate to `y`, which `compute_largest_predecessors`
computes exactly.

The lower envelope stays optimal under these conditions:

* `U_i` is monotone. A faster state must not have a slower fastest successor.
  This is the condition of Lemma 1 of the TOPP-RA paper.
* `L_i(x) ≤ U_i(x)`, so every state has a successor interval.
* `x ≤ B_i(y) ↔ L_i(x) ≤ y`, which defines `B_i`.
* `y ≤ U_i(B_i(y))`: from the largest predecessor of `y`, full acceleration
  reaches at least `y`.

The library stops a curve where it crosses the MVC. The curves here continue,
which can only lower the envelope where a curve returns under the MVC.
-/

/-- The bounds of one integration step at every stage. -/
structure StepBounds where
  /-- `U_i(x)`: the successor after full acceleration. -/
  upper : ℕ → ℝ → ℝ
  /-- `L_i(x)`: the successor after full deceleration. -/
  lower : ℕ → ℝ → ℝ
  /-- `B_i(y)`: the largest predecessor whose full deceleration reaches `y`. -/
  predecessor : ℕ → ℝ → ℝ

namespace StepBounds

variable (S : StepBounds) (N : ℕ) (cap : ℕ → ℝ)

/-- The conditions listed in the section documentation, for every stage. -/
structure IsRegular : Prop where
  monotone_upper : ∀ i < N, Monotone (S.upper i)
  lower_le_upper : ∀ i < N, ∀ x, S.lower i x ≤ S.upper i x
  le_predecessor_iff : ∀ i < N, ∀ x y, x ≤ S.predecessor i y ↔ S.lower i x ≤ y
  le_upper_predecessor : ∀ i < N, ∀ y, y ≤ S.upper i (S.predecessor i y)
  upper_nonneg : ∀ i < N, ∀ x, 0 ≤ x → 0 ≤ S.upper i x
  predecessor_nonneg : ∀ i < N, ∀ y, 0 ≤ y → 0 ≤ S.predecessor i y
  cap_nonneg : ∀ j ≤ N, 0 ≤ cap j

/-- Squared speeds under the MVC whose steps respect the bounds. -/
def IsFeasible (x : ℕ → ℝ) : Prop :=
  (∀ i ≤ N, 0 ≤ x i ∧ x i ≤ cap i) ∧
    ∀ i < N, S.lower i (x i) ≤ x (i + 1) ∧ x (i + 1) ≤ S.upper i (x i)

/-- Forward integration from the MVC point `j`, at stage `j + k`. -/
noncomputable def forwardCurve (j : ℕ) : ℕ → ℝ
  | 0 => cap j
  | k + 1 => S.upper (j + k) (forwardCurve j k)

/-- Backward integration from the MVC point `j`, at stage `j - k`. -/
noncomputable def backwardCurve (j : ℕ) : ℕ → ℝ
  | 0 => cap j
  | k + 1 => S.predecessor (j - (k + 1)) (backwardCurve j k)

/-- The curve integrated from the MVC point `j`, at stage `i`. -/
noncomputable def curve (j i : ℕ) : ℝ :=
  if j ≤ i then S.forwardCurve cap j (i - j) else S.backwardCurve cap j (j - i)

/-- The lower envelope of the curves from every MVC point. -/
noncomputable def envelope (i : ℕ) : ℝ :=
  (Finset.range (N + 1)).inf' Finset.nonempty_range_add_one fun j => S.curve cap j i

theorem curve_self (j : ℕ) : S.curve cap j j = cap j := by
  simp [curve, forwardCurve]

theorem curve_forward {j i : ℕ} (h_after : j ≤ i) :
    S.curve cap j (i + 1) = S.upper i (S.curve cap j i) := by
  have h_index : i + 1 - j = (i - j) + 1 := by omega
  simp only [curve, h_after, show j ≤ i + 1 by omega, ite_true, h_index, forwardCurve]
  congr 1
  omega

theorem curve_backward {j i : ℕ} (h_before : i < j) :
    S.curve cap j i = S.predecessor i (S.curve cap j (i + 1)) := by
  have h_not : ¬ j ≤ i := by omega
  rcases (Nat.succ_le_of_lt h_before).eq_or_lt with h_next | h_later
  · subst h_next
    simp [curve, h_not, backwardCurve, forwardCurve]
  · have h_not_next : ¬ j ≤ i + 1 := by omega
    have h_index : j - i = (j - (i + 1)) + 1 := by omega
    simp only [curve, h_not, h_not_next, ite_false, h_index, backwardCurve]
    congr 1
    omega

variable {S N cap}

theorem curve_nonneg (h_regular : S.IsRegular N cap) {j i : ℕ} (h_j : j ≤ N)
    (h_i : i ≤ N) : 0 ≤ S.curve cap j i := by
  rcases le_or_gt j i with h_after | h_before
  · induction i, h_after using Nat.le_induction with
    | base => rw [curve_self]; exact h_regular.cap_nonneg j h_j
    | succ i h_after h_inner =>
      rw [S.curve_forward cap h_after]
      exact h_regular.upper_nonneg i (by omega) _ (h_inner (by omega))
  · induction h_gap : j - i generalizing i with
    | zero => omega
    | succ k h_inner =>
      rw [S.curve_backward cap h_before]
      refine h_regular.predecessor_nonneg i (by omega) _ ?_
      rcases (Nat.succ_le_of_lt h_before).eq_or_lt with h_next | h_later
      · rw [← h_next, curve_self]
        exact h_regular.cap_nonneg (i + 1) (by omega)
      · exact h_inner (by omega) h_later (by omega)

/-- Every feasible profile lies under every integrated curve. -/
theorem le_curve (h_regular : S.IsRegular N cap) {x : ℕ → ℝ}
    (h_feasible : S.IsFeasible N cap x) {j i : ℕ} (h_j : j ≤ N) (h_i : i ≤ N) :
    x i ≤ S.curve cap j i := by
  rcases le_or_gt j i with h_after | h_before
  · induction i, h_after using Nat.le_induction with
    | base => rw [curve_self]; exact (h_feasible.1 j h_j).2
    | succ i h_after h_inner =>
      rw [S.curve_forward cap h_after]
      exact (h_feasible.2 i (by omega)).2.trans
        (h_regular.monotone_upper i (by omega) (h_inner (by omega)))
  · induction h_gap : j - i generalizing i with
    | zero => omega
    | succ k h_inner =>
      rw [S.curve_backward cap h_before]
      have h_next : x (i + 1) ≤ S.curve cap j (i + 1) := by
        rcases (Nat.succ_le_of_lt h_before).eq_or_lt with h_same | h_later
        · rw [← h_same, curve_self]
          exact (h_feasible.1 (i + 1) (by omega)).2
        · exact h_inner (by omega) h_later (by omega)
      have h_stage : i < N := by omega
      -- `x i` can decelerate to `x (i + 1)`, so it can decelerate to anything above.
      rw [h_regular.le_predecessor_iff i h_stage]
      exact (h_feasible.2 i h_stage).1.trans h_next

theorem le_envelope (h_regular : S.IsRegular N cap) {x : ℕ → ℝ}
    (h_feasible : S.IsFeasible N cap x) {i : ℕ} (h_i : i ≤ N) :
    x i ≤ S.envelope N cap i :=
  Finset.le_inf' _ _ fun _ h_j =>
    le_curve h_regular h_feasible (Nat.lt_succ_iff.mp (Finset.mem_range.mp h_j)) h_i

/-- The envelope is attained by one of the curves. -/
theorem exists_envelope_eq (i : ℕ) :
    ∃ j ≤ N, S.envelope N cap i = S.curve cap j i := by
  obtain ⟨j, h_j, h_eq⟩ := Finset.exists_mem_eq_inf' Finset.nonempty_range_add_one
    fun j => S.curve cap j i
  exact ⟨j, Nat.lt_succ_iff.mp (Finset.mem_range.mp h_j), h_eq⟩

theorem envelope_le_curve {j : ℕ} (h_j : j ≤ N) (i : ℕ) :
    S.envelope N cap i ≤ S.curve cap j i :=
  Finset.inf'_le _ (Finset.mem_range.mpr (Nat.lt_succ_of_le h_j))

/-- The lower envelope of the curves is feasible. -/
theorem envelope_feasible (h_regular : S.IsRegular N cap) :
    S.IsFeasible N cap (S.envelope N cap) := by
  refine ⟨fun i h_i => ⟨?_, ?_⟩, fun i h_stage => ⟨?_, ?_⟩⟩
  · obtain ⟨j, h_j, h_eq⟩ := S.exists_envelope_eq (N := N) (cap := cap) i
    rw [h_eq]
    exact curve_nonneg h_regular h_j h_i
  · exact (envelope_le_curve h_i i).trans (by rw [curve_self])
  · -- The lower bound, through the largest predecessor of the minimizing curve.
    rw [← h_regular.le_predecessor_iff i h_stage]
    obtain ⟨k, h_k, h_eq⟩ := S.exists_envelope_eq (N := N) (cap := cap) (i + 1)
    rw [h_eq]
    rcases le_or_gt k i with h_after | h_before
    · rw [S.curve_forward cap h_after]
      have h_self : S.curve cap k i ≤ S.predecessor i (S.upper i (S.curve cap k i)) :=
        (h_regular.le_predecessor_iff i h_stage _ _).mpr
          (h_regular.lower_le_upper i h_stage _)
      exact (envelope_le_curve h_k i).trans h_self
    · rw [← S.curve_backward cap h_before]
      exact envelope_le_curve h_k i
  · -- The upper bound, through the fastest successor of the minimizing curve.
    obtain ⟨j, h_j, h_eq⟩ := S.exists_envelope_eq (N := N) (cap := cap) i
    rw [h_eq]
    rcases le_or_gt j i with h_after | h_before
    · rw [← S.curve_forward cap h_after]
      exact envelope_le_curve h_j (i + 1)
    · rw [S.curve_backward cap h_before]
      exact (envelope_le_curve h_j (i + 1)).trans
        (h_regular.le_upper_predecessor i h_stage _)

/-- With state-dependent bounds, the lower envelope has the least travel time
among feasible profiles. -/
theorem envelope_travelTime_le (h_regular : S.IsRegular N cap) {steps : Fin N → ℝ}
    (h_steps : ∀ i, 0 ≤ steps i) {x : ℕ → ℝ} (h_feasible : S.IsFeasible N cap x)
    (h_domain : (fun j : Fin (N + 1) => x j) ∈ gridDomain N) :
    travelTime N steps (fun j => S.envelope N cap j) ≤ travelTime N steps (fun j => x j) :=
  DiscreteTopp.travelTime_le_of_le h_steps h_domain fun j =>
    le_envelope h_regular h_feasible (Nat.lt_succ_iff.mp j.isLt)

end StepBounds

end NumericalIntegration

end TimeParam

end
