module

public import Mathlib
public import TimeParam.Reachability

/-!
# The greedy forward pass is not optimal in general

Lemma 2 of the TOPP-RA paper notes that the largest successor can decrease
when the state grows. This file shows that the greedy forward pass then loses
optimality, on a two-interval instance with `Δ = 1/2`, so `x_{i+1} = x_i + u`:

* Stage 0 starts at `x₀ = 1` with `-1 ≤ u ≤ 0`.
* Stage 1 allows `0 ≤ x ≤ 1` and `0 ≤ x + u ≤ 1 - x`. Its constraint
  `x + u ≤ 1 - x` has `a = 1` and `b = 2`, which breaks the small-step
  condition `2 Δ b ≤ a` of `TimeParam.PolytopeStages`.
* The target is `[0, 1]`.

Greedy takes `x₁ = 1` and is then forced to `x₂ = 0`, for a travel time of
`3/2`. Slowing down to `x₁ = 9/25` allows `x₂ = 16/25` and takes `75/56`.
-/

@[expose] public section

namespace TimeParam

open Real

/-- The two-interval instance described in the module documentation. -/
noncomputable def greedyCounterexample : DiscreteTopp where
  stageCount := 2
  step := fun _ => 1 / 2
  admissible := fun i =>
    if i = 0 then {p | p.2 = 1 ∧ -1 ≤ p.1 ∧ p.1 ≤ 0}
    else {p | 0 ≤ p.2 ∧ p.2 ≤ 1 ∧ 0 ≤ p.2 + p.1 ∧ p.2 + p.1 ≤ 1 - p.2}
  target := Set.Icc 0 1

namespace GreedyCounterexample

/-- The greedy parameterization `1, 1, 0`. -/
noncomputable def greedy (j : ℕ) : ℝ := if j < 2 then 1 else 0

/-- A slower start that ends faster: `1, 9/25, 16/25`. -/
noncomputable def slowStart (j : ℕ) : ℝ :=
  if j = 0 then 1 else if j = 1 then 9 / 25 else 16 / 25

theorem reach_zero_iff (y : ℝ) :
    y ∈ greedyCounterexample.reach 0 1 ↔ 0 ≤ y ∧ y ≤ 1 := by
  simp only [DiscreteTopp.reach, greedyCounterexample, ite_true, Set.mem_ofPred_eq]
  constructor
  · rintro ⟨u, ⟨-, h_lower, h_upper⟩, rfl⟩
    constructor <;> linarith
  · rintro ⟨h_lower, h_upper⟩
    exact ⟨y - 1, ⟨trivial, by linarith, by linarith⟩, by ring⟩

theorem reach_one_iff (x y : ℝ) :
    y ∈ greedyCounterexample.reach 1 x ↔
      0 ≤ x ∧ x ≤ 1 ∧ 0 ≤ y ∧ y ≤ 1 - x := by
  simp only [DiscreteTopp.reach, greedyCounterexample, one_ne_zero, ite_false,
    Set.mem_ofPred_eq]
  constructor
  · rintro ⟨u, ⟨h_nonneg, h_cap, h_lower, h_upper⟩, rfl⟩
    exact ⟨h_nonneg, h_cap, by linarith, by linarith⟩
  · rintro ⟨h_nonneg, h_cap, h_lower, h_upper⟩
    exact ⟨y - x, ⟨h_nonneg, h_cap, by linarith, by linarith⟩, by ring⟩

theorem controllable_two :
    greedyCounterexample.controllable 2 = Set.Icc 0 1 :=
  greedyCounterexample.controllable_stageCount

theorem mem_controllable_one {x : ℝ} (h_lower : 0 ≤ x) (h_upper : x ≤ 1) :
    x ∈ greedyCounterexample.controllable 1 := by
  rw [greedyCounterexample.controllable_eq_oneStep (by decide), controllable_two]
  exact ⟨0, (reach_one_iff x 0).mpr ⟨h_lower, h_upper, le_rfl, by linarith⟩,
    ⟨le_rfl, zero_le_one⟩⟩

theorem greedy_isGreedy : greedyCounterexample.IsGreedy greedy := by
  intro j h_stage
  have h_stage' : j < 2 := h_stage
  interval_cases j
  · refine ⟨⟨(reach_zero_iff _).mpr ?_, mem_controllable_one ?_ ?_⟩, ?_⟩ <;>
      norm_num [greedy]
    rintro y ⟨h_reach, -⟩
    exact ((reach_zero_iff y).mp (by simpa [greedy] using h_reach)).2
  · refine ⟨⟨(reach_one_iff _ _).mpr ?_, ?_⟩, ?_⟩
    · norm_num [greedy]
    · rw [controllable_two]
      norm_num [greedy]
    · rintro y ⟨h_reach, -⟩
      have h_bounds := (reach_one_iff _ y).mp h_reach
      norm_num [greedy] at h_bounds ⊢
      linarith

theorem slowStart_admissible : greedyCounterexample.IsAdmissibleFrom 0 slowStart := by
  refine ⟨fun j _ h_stage => ?_, ?_⟩
  · have h_stage' : j < 2 := h_stage
    interval_cases j
    · exact (reach_zero_iff _).mpr (by norm_num [slowStart])
    · exact (reach_one_iff _ _).mpr (by norm_num [slowStart])
  · show slowStart 2 ∈ Set.Icc 0 1
    norm_num [slowStart]

theorem sqrt_of_square {r : ℝ} (h_nonneg : 0 ≤ r) : √(r ^ 2) = r := Real.sqrt_sq h_nonneg

theorem greedy_travelTime :
    travelTime 2 (fun i => greedyCounterexample.step i) (fun j => greedy j) = 3 / 2 := by
  simp [travelTime, intervalTime, Fin.sum_univ_two, greedyCounterexample, greedy]
  norm_num

theorem slowStart_travelTime :
    travelTime 2 (fun i => greedyCounterexample.step i) (fun j => slowStart j) = 75 / 56 := by
  have h_first : √(9 / 25 : ℝ) = 3 / 5 := by
    rw [show (9 / 25 : ℝ) = (3 / 5) ^ 2 by norm_num, sqrt_of_square (by norm_num)]
  have h_second : √(16 / 25 : ℝ) = 4 / 5 := by
    rw [show (16 / 25 : ℝ) = (4 / 5) ^ 2 by norm_num, sqrt_of_square (by norm_num)]
  simp [travelTime, intervalTime, Fin.sum_univ_two, greedyCounterexample, slowStart,
    h_first, h_second]
  norm_num

/-- Greedy is beaten by an admissible parameterization from the same start. -/
theorem greedy_not_optimal :
    greedyCounterexample.IsGreedy greedy ∧
      greedyCounterexample.IsAdmissibleFrom 0 slowStart ∧ slowStart 0 = greedy 0 ∧
      travelTime 2 (fun i => greedyCounterexample.step i) (fun j => slowStart j) <
        travelTime 2 (fun i => greedyCounterexample.step i) (fun j => greedy j) := by
  refine ⟨greedy_isGreedy, slowStart_admissible, by norm_num [slowStart, greedy], ?_⟩
  rw [greedy_travelTime, slowStart_travelTime]
  norm_num

end GreedyCounterexample

end TimeParam

end
