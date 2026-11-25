module

public import Mathlib
public import TimeParam.Convexity

/-!
# Reachability analysis of the discretized TOPP problem

Formalizes the core results of Pham and Pham, "A New Approach to
Time-Optimal Path Parameterization Based on Reachability Analysis", IEEE
T-RO, 2018 (TOPP-RA). `src/timeparam/algorithms/reachability.py` implements
the algorithm.

A discretized instance has stages `0, …, N`. At stage `i < N` the state is
the squared path speed `x_i`. A control `u` is admissible when `(u, x_i)` lies
in the admissible set of the stage, and it leads to `x_{i+1} = x_i + 2 Δ_i u`.
The last state must lie in a target set.

Main results:

* `convex_controllable`: with convex admissible sets, every controllable set
  is convex, that is, an interval of the real line.
* `exists_admissible_iff_mem_controllable`: an admissible parameterization
  from `x₀` exists exactly when `x₀` lies in the first controllable set. This
  is the completeness theorem of the paper.
* `greedy_dominates`: the greedy forward pass is component-wise at least as
  fast as any admissible parameterization, provided larger states never have
  smaller best successors (`DominatesSuccessors`). The paper's Lemma 1
  assumes the same through a monotone upper successor, and
  `dominatesSuccessors_of_monotoneOn` derives one from the other.
* `greedy_travelTime_le`: under the same condition the greedy
  parameterization has the least travel time.
-/

@[expose] public section

namespace TimeParam

/-- A discretized time-optimal path parameterization instance. -/
structure DiscreteTopp where
  /-- Number of grid intervals `N`. -/
  stageCount : ℕ
  /-- Length `Δ_i` of grid interval `i`. -/
  step : ℕ → ℝ
  /-- Admissible pairs `(u, x)` of path acceleration and squared speed. -/
  admissible : ℕ → Set (ℝ × ℝ)
  /-- Allowed squared speeds at the end of the path. -/
  target : Set ℝ

namespace DiscreteTopp

variable (P : DiscreteTopp)

/-- Squared speeds reachable in one admissible step from `x` at stage `i`. -/
def reach (i : ℕ) (x : ℝ) : Set ℝ :=
  {y | ∃ u, (u, x) ∈ P.admissible i ∧ y = x + 2 * P.step i * u}

/-- States at stage `i` with an admissible step into `S`. -/
def oneStep (i : ℕ) (S : Set ℝ) : Set ℝ :=
  {x | (P.reach i x ∩ S).Nonempty}

/-- Controllable sets indexed by the number of stages left. -/
def controllableFromEnd : ℕ → Set ℝ
  | 0 => P.target
  | k + 1 => P.oneStep (P.stageCount - (k + 1)) (controllableFromEnd k)

/-- The controllable set `K_i`: states at stage `i` that can reach the
target. -/
def controllable (i : ℕ) : Set ℝ :=
  P.controllableFromEnd (P.stageCount - i)

theorem controllable_stageCount : P.controllable P.stageCount = P.target := by
  simp [controllable, controllableFromEnd]

theorem controllable_eq_oneStep {i : ℕ} (h_stage : i < P.stageCount) :
    P.controllable i = P.oneStep i (P.controllable (i + 1)) := by
  unfold controllable
  obtain ⟨k, h_left⟩ : ∃ k, P.stageCount - i = k + 1 := ⟨P.stageCount - (i + 1), by omega⟩
  rw [h_left, controllableFromEnd]
  have h_stage_index : P.stageCount - (k + 1) = i := by omega
  have h_next_left : P.stageCount - (i + 1) = k := by omega
  rw [h_stage_index, h_next_left]

/-- `x` takes admissible steps from stage `i` on and ends in the target. The
controls stay implicit in `reach`. -/
def IsAdmissibleFrom (i : ℕ) (x : ℕ → ℝ) : Prop :=
  (∀ j, i ≤ j → j < P.stageCount → x (j + 1) ∈ P.reach j (x j)) ∧
    x P.stageCount ∈ P.target

/-! ### Controllable sets are intervals -/

theorem convex_reach {i : ℕ} (h_admissible : Convex ℝ (P.admissible i)) (x : ℝ) :
    Convex ℝ (P.reach i x) := by
  rintro y₁ ⟨u₁, h_pair₁, rfl⟩ y₂ ⟨u₂, h_pair₂, rfl⟩ a b ha hb hab
  refine ⟨a * u₁ + b * u₂, ?_, ?_⟩
  · have h_mixed := h_admissible h_pair₁ h_pair₂ ha hb hab
    have h_pair : a • (u₁, x) + b • (u₂, x) = (a * u₁ + b * u₂, x) := by
      ext <;> simp
      linear_combination x * hab
    rwa [h_pair] at h_mixed
  · simp only [smul_eq_mul]
    linear_combination x * hab

theorem convex_oneStep {i : ℕ} {S : Set ℝ} (h_admissible : Convex ℝ (P.admissible i))
    (h_set : Convex ℝ S) : Convex ℝ (P.oneStep i S) := by
  let successor : ℝ × ℝ →ₗ[ℝ] ℝ :=
    LinearMap.snd ℝ ℝ ℝ + (2 * P.step i) • LinearMap.fst ℝ ℝ ℝ
  have h_projection :
      P.oneStep i S = LinearMap.snd ℝ ℝ ℝ '' (P.admissible i ∩ successor ⁻¹' S) := by
    ext x
    constructor
    · rintro ⟨y, ⟨u, h_pair, rfl⟩, h_target⟩
      exact ⟨(u, x), ⟨h_pair, by simpa [successor, mul_comm, mul_left_comm] using h_target⟩, rfl⟩
    · rintro ⟨⟨u, x'⟩, ⟨h_pair, h_target⟩, rfl⟩
      exact ⟨_, ⟨u, h_pair, rfl⟩, by simpa [successor, mul_comm, mul_left_comm] using h_target⟩
  rw [h_projection]
  exact (h_admissible.inter (h_set.linear_preimage successor)).linear_image _

theorem convex_controllable (h_admissible : ∀ i, Convex ℝ (P.admissible i))
    (h_target : Convex ℝ P.target) (i : ℕ) : Convex ℝ (P.controllable i) := by
  have h_from_end : ∀ k, Convex ℝ (P.controllableFromEnd k) := by
    intro k
    induction k with
    | zero => exact h_target
    | succ k h_inner => exact P.convex_oneStep (h_admissible _) h_inner
  exact h_from_end _

/-! ### Completeness -/

/-- Every state of an admissible parameterization is controllable. -/
theorem mem_controllable_of_admissible {i : ℕ} {x : ℕ → ℝ}
    (h_admissible : P.IsAdmissibleFrom i x) {j : ℕ} (h_start : i ≤ j)
    (h_end : j ≤ P.stageCount) : x j ∈ P.controllable j := by
  induction h_left : P.stageCount - j generalizing j with
  | zero =>
    have h_last : j = P.stageCount := by omega
    subst h_last
    rw [controllable_stageCount]
    exact h_admissible.2
  | succ k h_inner =>
    have h_stage : j < P.stageCount := by omega
    rw [P.controllable_eq_oneStep h_stage]
    exact ⟨x (j + 1), h_admissible.1 j h_start h_stage,
      h_inner (by omega) (by omega) (by omega)⟩

/-- Every controllable state starts an admissible parameterization. -/
theorem exists_admissible_of_mem_controllable {i : ℕ} (h_end : i ≤ P.stageCount)
    {x₀ : ℝ} (h_controllable : x₀ ∈ P.controllable i) :
    ∃ x : ℕ → ℝ, x i = x₀ ∧ P.IsAdmissibleFrom i x := by
  induction h_left : P.stageCount - i generalizing i x₀ with
  | zero =>
    have h_last : i = P.stageCount := by omega
    subst h_last
    rw [controllable_stageCount] at h_controllable
    exact ⟨fun _ => x₀, rfl, fun j h_start h_stage => absurd h_stage (by omega),
      h_controllable⟩
  | succ k h_inner =>
    have h_stage : i < P.stageCount := by omega
    rw [P.controllable_eq_oneStep h_stage] at h_controllable
    obtain ⟨y, h_reach, h_next⟩ := h_controllable
    obtain ⟨x', h_first, h_rest⟩ := h_inner (by omega) h_next (by omega)
    refine ⟨Function.update x' i x₀, by simp, fun j h_start h_stage' => ?_, ?_⟩
    · rcases h_start.eq_or_lt with h_same | h_later
      · subst h_same
        simpa [Function.update_apply, h_first] using h_reach
      · rw [Function.update_of_ne (by omega), Function.update_of_ne (by omega)]
        exact h_rest.1 j h_later h_stage'
    · rw [Function.update_of_ne (by omega)]
      exact h_rest.2

/-- Completeness: an admissible parameterization from `x₀` exists exactly
when `x₀` is controllable, so the backward pass decides feasibility. -/
theorem exists_admissible_iff_mem_controllable (x₀ : ℝ) :
    (∃ x : ℕ → ℝ, x 0 = x₀ ∧ P.IsAdmissibleFrom 0 x) ↔ x₀ ∈ P.controllable 0 := by
  constructor
  · rintro ⟨x, rfl, h_admissible⟩
    exact P.mem_controllable_of_admissible h_admissible le_rfl (Nat.zero_le _)
  · exact P.exists_admissible_of_mem_controllable (Nat.zero_le _)

/-! ### Optimality of the greedy forward pass -/

/-- At stage `i`, a larger controllable state has a controllable successor at
least as large as any controllable successor of a smaller state. -/
def DominatesSuccessors (i : ℕ) : Prop :=
  ∀ x' x, x' ∈ P.controllable i → x ∈ P.controllable i → x' ≤ x →
    ∀ y' ∈ P.reach i x' ∩ P.controllable (i + 1),
      ∃ y ∈ P.reach i x ∩ P.controllable (i + 1), y' ≤ y

/-- The greedy forward pass: every step picks the largest controllable
successor. -/
def IsGreedy (g : ℕ → ℝ) : Prop :=
  ∀ j < P.stageCount, IsGreatest (P.reach j (g j) ∩ P.controllable (j + 1)) (g (j + 1))

theorem greedy_mem_controllable {g : ℕ → ℝ} (h_greedy : P.IsGreedy g)
    (h_start : g 0 ∈ P.controllable 0) {j : ℕ} (h_end : j ≤ P.stageCount) :
    g j ∈ P.controllable j := by
  cases j with
  | zero => exact h_start
  | succ j => exact (h_greedy j (by omega)).1.2

theorem greedy_admissible {g : ℕ → ℝ} (h_greedy : P.IsGreedy g)
    (h_start : g 0 ∈ P.controllable 0) : P.IsAdmissibleFrom 0 g := by
  refine ⟨fun j _ h_stage => (h_greedy j h_stage).1.1, ?_⟩
  rw [← controllable_stageCount]
  exact P.greedy_mem_controllable h_greedy h_start le_rfl

/-- The greedy parameterization is component-wise at least as fast as any
admissible parameterization that starts no faster. -/
theorem greedy_dominates (h_dominates : ∀ i < P.stageCount, P.DominatesSuccessors i)
    {g x : ℕ → ℝ} (h_greedy : P.IsGreedy g) (h_greedy_start : g 0 ∈ P.controllable 0)
    (h_admissible : P.IsAdmissibleFrom 0 x) (h_start : x 0 ≤ g 0) {j : ℕ}
    (h_end : j ≤ P.stageCount) : x j ≤ g j := by
  induction j with
  | zero => exact h_start
  | succ j h_inner =>
    have h_stage : j < P.stageCount := by omega
    obtain ⟨y, h_greedy_reach, h_dominated⟩ :=
      h_dominates j h_stage (x j) (g j)
        (P.mem_controllable_of_admissible h_admissible (Nat.zero_le _) h_stage.le)
        (P.greedy_mem_controllable h_greedy h_greedy_start h_stage.le)
        (h_inner h_stage.le) (x (j + 1))
        ⟨h_admissible.1 j (Nat.zero_le _) h_stage,
          P.mem_controllable_of_admissible h_admissible (Nat.zero_le _) h_end⟩
    exact h_dominated.trans ((h_greedy j h_stage).2 h_greedy_reach)

/-- The paper's sufficient condition (Lemma 1): the largest successor `top x`
exists and does not decrease on the controllable set. -/
theorem dominatesSuccessors_of_monotoneOn {i : ℕ} (h_stage : i < P.stageCount)
    (h_admissible : Convex ℝ (P.admissible i)) (top : ℝ → ℝ)
    (h_top : ∀ x ∈ P.controllable i, IsGreatest (P.reach i x) (top x))
    (h_monotone : MonotoneOn top (P.controllable i)) : P.DominatesSuccessors i := by
  intro x' x h_smaller h_larger h_le y' ⟨h_reach', h_next'⟩
  rw [P.controllable_eq_oneStep h_stage] at h_larger
  obtain ⟨z, h_reach_z, h_next_z⟩ := h_larger
  rcases le_or_gt y' z with h_below | h_above
  · exact ⟨z, ⟨h_reach_z, h_next_z⟩, h_below⟩
  · have h_larger' : x ∈ P.controllable i := by
      rw [P.controllable_eq_oneStep h_stage]
      exact ⟨z, h_reach_z, h_next_z⟩
    have h_top_bound : y' ≤ top x :=
      ((h_top x' h_smaller).2 h_reach').trans (h_monotone h_smaller h_larger' h_le)
    have h_interval := (convex_iff_ordConnected.mp (P.convex_reach h_admissible x)).out
      h_reach_z (h_top x h_larger').1
    exact ⟨y', ⟨h_interval ⟨h_above.le, h_top_bound⟩, h_next'⟩, le_rfl⟩

/-- Faster squared speeds at every grid point give a shorter travel time. -/
theorem travelTime_le_of_le {n : ℕ} {steps : Fin n → ℝ} (h_steps : ∀ i, 0 ≤ steps i)
    {x g : Fin (n + 1) → ℝ} (h_domain : x ∈ gridDomain n) (h_le : ∀ j, x j ≤ g j) :
    travelTime n steps g ≤ travelTime n steps x := by
  unfold travelTime intervalTime
  refine Finset.sum_le_sum fun i _ => ?_
  exact div_le_div_of_nonneg_left (mul_nonneg zero_le_two (h_steps i))
    (speed_sum_pos (h_domain i))
    (add_le_add (Real.sqrt_le_sqrt (h_le _)) (Real.sqrt_le_sqrt (h_le _)))

/-- Time optimality: when successors dominate, no admissible parameterization
from the same start beats the greedy one. -/
theorem greedy_travelTime_le (h_dominates : ∀ i < P.stageCount, P.DominatesSuccessors i)
    (h_steps : ∀ i, 0 ≤ P.step i) {g x : ℕ → ℝ} (h_greedy : P.IsGreedy g)
    (h_admissible : P.IsAdmissibleFrom 0 x) (h_start : x 0 = g 0)
    (h_domain : (fun j : Fin (P.stageCount + 1) => x j) ∈ gridDomain P.stageCount) :
    travelTime P.stageCount (fun i => P.step i) (fun j => g j) ≤
      travelTime P.stageCount (fun i => P.step i) (fun j => x j) := by
  have h_greedy_start : g 0 ∈ P.controllable 0 := by
    rw [← h_start]
    exact P.mem_controllable_of_admissible h_admissible le_rfl (Nat.zero_le _)
  exact travelTime_le_of_le (fun i => h_steps i) h_domain fun j =>
    P.greedy_dominates h_dominates h_greedy h_greedy_start h_admissible h_start.le
      (Nat.lt_succ_iff.mp j.isLt)

end DiscreteTopp

end TimeParam

end
