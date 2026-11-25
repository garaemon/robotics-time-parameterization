module

public import Mathlib

/-!
# The clamped cubic spline system of ISP

The knot accelerations `a` of a clamped cubic spline solve a tridiagonal
system: row `i` reads

  `μᵢ a_{i-1} + 2 aᵢ + λᵢ a_{i+1} = rᵢ`,

with neighbor weights `μᵢ, λᵢ ≥ 0` that sum to at most one. In the interior
`μᵢ = h_{i-1} / (h_{i-1} + hᵢ)` and `λᵢ = 1 - μᵢ`. The first row has `μ = 0`
and `λ = 1`, the last row `μ = 1` and `λ = 0`. `fit_clamped_cubic_spline` in
`src/timeparam/algorithms/isp.py` solves the system with the Thomas
algorithm.

This file proves:

* `two_mul_abs_le`: every row bounds its unknown by its neighbors,
  `2 |aᵢ| ≤ |rᵢ| + μᵢ |a_{i-1}| + λᵢ |a_{i+1}|`. The termination proof of
  ISP's loop rests on this inequality.
* `existsUnique_solution`: the system has exactly one solution for every
  right-hand side, so the spline is well defined.
-/

@[expose] public section

namespace TimeParam

namespace SplineSystem

variable {m : ℕ}

/-- Neighbor weights of a tridiagonal system with diagonal `2`. -/
structure Weights (m : ℕ) where
  lower : Fin m → ℝ
  upper : Fin m → ℝ
  lower_nonneg : ∀ i, 0 ≤ lower i
  upper_nonneg : ∀ i, 0 ≤ upper i
  sum_le_one : ∀ i, lower i + upper i ≤ 1

/-- The unknown of the previous row, or `0` in the first row. -/
def below (a : Fin m → ℝ) (i : Fin m) : ℝ :=
  if h : 0 < i.val then a ⟨i.val - 1, by omega⟩ else 0

/-- The unknown of the next row, or `0` in the last row. -/
def above (a : Fin m → ℝ) (i : Fin m) : ℝ :=
  if h : i.val + 1 < m then a ⟨i.val + 1, h⟩ else 0

/-- The left-hand side of row `i`. -/
def row (w : Weights m) (a : Fin m → ℝ) (i : Fin m) : ℝ :=
  w.lower i * below a i + 2 * a i + w.upper i * above a i

/-- The system as a linear map. -/
def toLinearMap (w : Weights m) : (Fin m → ℝ) →ₗ[ℝ] (Fin m → ℝ) where
  toFun a := row w a
  map_add' a b := by
    funext i
    simp only [row, below, above, Pi.add_apply]
    split_ifs <;> ring
  map_smul' c a := by
    funext i
    simp only [row, below, above, Pi.smul_apply, smul_eq_mul, RingHom.id_apply]
    split_ifs <;> ring

theorem abs_below_le {a : Fin m → ℝ} {bound : ℝ} (h_bound : ∀ j, |a j| ≤ bound)
    (h_nonneg : 0 ≤ bound) (i : Fin m) : |below a i| ≤ bound := by
  unfold below
  split_ifs
  · exact h_bound _
  · simpa using h_nonneg

theorem abs_above_le {a : Fin m → ℝ} {bound : ℝ} (h_bound : ∀ j, |a j| ≤ bound)
    (h_nonneg : 0 ≤ bound) (i : Fin m) : |above a i| ≤ bound := by
  unfold above
  split_ifs
  · exact h_bound _
  · simpa using h_nonneg

/-- Each row bounds its unknown by its right-hand side and its neighbors. -/
theorem two_mul_abs_le (w : Weights m) (a : Fin m → ℝ) (i : Fin m) :
    2 * |a i| ≤ |row w a i| + w.lower i * |below a i| + w.upper i * |above a i| := by
  have h_diagonal : 2 * a i = row w a i - w.lower i * below a i - w.upper i * above a i := by
    unfold row
    ring
  calc 2 * |a i| = |2 * a i| := by rw [abs_mul, abs_two]
    _ = |row w a i - w.lower i * below a i - w.upper i * above a i| := by rw [h_diagonal]
    _ ≤ |row w a i| + |w.lower i * below a i| + |w.upper i * above a i| := by
        have := abs_sub (row w a i - w.lower i * below a i) (w.upper i * above a i)
        have := abs_sub (row w a i) (w.lower i * below a i)
        linarith
    _ = |row w a i| + w.lower i * |below a i| + w.upper i * |above a i| := by
        rw [abs_mul, abs_mul, abs_of_nonneg (w.lower_nonneg i), abs_of_nonneg (w.upper_nonneg i)]

/-- With every unknown bounded by `bound`, each row gives
`2 |aᵢ| ≤ |rᵢ| + bound`. -/
theorem two_mul_abs_le_of_bound (w : Weights m) {a : Fin m → ℝ} {bound : ℝ}
    (h_bound : ∀ j, |a j| ≤ bound) (i : Fin m) :
    2 * |a i| ≤ |row w a i| + bound := by
  have h_nonneg : 0 ≤ bound := (abs_nonneg _).trans (h_bound i)
  have h_row := two_mul_abs_le w a i
  have h_lower := mul_le_mul_of_nonneg_left (abs_below_le h_bound h_nonneg i) (w.lower_nonneg i)
  have h_upper := mul_le_mul_of_nonneg_left (abs_above_le h_bound h_nonneg i) (w.upper_nonneg i)
  nlinarith [w.sum_le_one i]

/-- The homogeneous system has only the zero solution. -/
theorem eq_zero_of_row_eq_zero (w : Weights m) {a : Fin m → ℝ} (h_zero : row w a = 0) :
    a = 0 := by
  rcases isEmpty_or_nonempty (Fin m) with h_empty | h_nonempty
  · exact funext fun i => (IsEmpty.false i).elim
  obtain ⟨k, -, h_max⟩ := Finset.exists_max_image Finset.univ (fun j => |a j|)
    Finset.univ_nonempty
  have h_bound : ∀ j, |a j| ≤ |a k| := fun j => h_max j (Finset.mem_univ j)
  have h_largest := two_mul_abs_le_of_bound w h_bound k
  rw [h_zero, Pi.zero_apply, abs_zero, zero_add] at h_largest
  have h_k_zero : |a k| = 0 := le_antisymm (by linarith) (abs_nonneg _)
  funext j
  exact abs_eq_zero.mp (le_antisymm (h_k_zero ▸ h_bound j) (abs_nonneg _))

/-- The spline system has exactly one solution for every right-hand side. -/
theorem existsUnique_solution (w : Weights m) (r : Fin m → ℝ) :
    ∃! a : Fin m → ℝ, row w a = r := by
  have h_injective : Function.Injective (toLinearMap w) := by
    rw [← LinearMap.ker_eq_bot, LinearMap.ker_eq_bot']
    exact fun a h_zero => eq_zero_of_row_eq_zero w h_zero
  obtain ⟨a, h_solves⟩ := LinearMap.injective_iff_surjective.mp h_injective r
  exact ⟨a, h_solves, fun b h_b => h_injective (h_b.trans h_solves.symm)⟩

end SplineSystem

end TimeParam

end
