module

public import Mathlib

/-!
# Time-optimal jerk-limited rest-to-rest motion

Ruckig (Berscheid and Kröger, RSS 2021) moves one joint from rest to rest
with the seven-phase jerk-limited profile. `BangBang.lean` proves the bound
for the case where only the jerk limit is active. This file covers the
profiles where the acceleration limit `A`, the velocity limit `V`, or both
are active:

* Regime II, acceleration saturated: `D ≤ A T² / 4 - A² T / (2 J)`.
* Regime III, velocity saturated: `D ≤ V (T - 2 √(V / J))`.
* Regime IV, both saturated: `D ≤ V (T - V / A - A / J)`.

Each bound equals the distance that the seven-phase profile of duration `T`
covers, so no motion within the limits reaches the same distance sooner.

The proofs use dual certificates. For any continuously differentiable
weights `p` and `q`, the fundamental theorem of calculus gives

  `x β - x α + [p a + q v]_α^β = ∫ (p j + (p' + q) a + (q' + 1) v)`.

The integrand is at most `J |p| + A |p' + q| + V |q' + 1|`. On every phase
of the optimal profile the weights are chosen so that only the saturated
quantity appears, and the pieces are chained. A jump of `q` at the start or
end of the cruise phase costs `V` times the jump.
-/

@[expose] public section

namespace TimeParam

namespace RestToRest

open Set intervalIntegral MeasureTheory

/-- A motion of one joint from rest at position `0` to rest at time `T`. The
jerk may jump at countably many switch times. -/
structure Motion (T : ℝ) where
  position : ℝ → ℝ
  velocity : ℝ → ℝ
  acceleration : ℝ → ℝ
  jerk : ℝ → ℝ
  switches : Set ℝ
  countable_switches : switches.Countable
  hasDerivAt_position : ∀ t, HasDerivAt position (velocity t) t
  hasDerivAt_velocity : ∀ t, HasDerivAt velocity (acceleration t) t
  continuous_acceleration : Continuous acceleration
  hasDerivAt_acceleration : ∀ t ∈ Ioo 0 T \ switches, HasDerivAt acceleration (jerk t) t
  integrable_jerk : IntervalIntegrable jerk volume 0 T
  position_start : position 0 = 0
  velocity_start : velocity 0 = 0
  velocity_end : velocity T = 0
  acceleration_start : acceleration 0 = 0
  acceleration_end : acceleration T = 0

/-- The velocity, acceleration, and jerk limits hold during the motion. -/
structure WithinLimits {T : ℝ} (M : Motion T) (V A J : ℝ) : Prop where
  velocity : ∀ t ∈ Icc 0 T, |M.velocity t| ≤ V
  acceleration : ∀ t ∈ Icc 0 T, |M.acceleration t| ≤ A
  jerk : ∀ t ∈ Icc 0 T, |M.jerk t| ≤ J

variable {T : ℝ} (M : Motion T)

theorem continuous_velocity : Continuous M.velocity :=
  continuous_iff_continuousAt.mpr fun t => (M.hasDerivAt_velocity t).continuousAt

theorem continuous_position : Continuous M.position :=
  continuous_iff_continuousAt.mpr fun t => (M.hasDerivAt_position t).continuousAt

/-- The certificate inequality on one piece `[α, β]` of `[0, T]`. -/
theorem piece_le {α β : ℝ} (h_start : 0 ≤ α) (h_order : α ≤ β) (h_end : β ≤ T)
    {p p' q q' g G : ℝ → ℝ} (h_p : ∀ t, HasDerivAt p (p' t) t)
    (h_q : ∀ t, HasDerivAt q (q' t) t) (h_p'_continuous : Continuous p')
    (h_q'_continuous : Continuous q') (h_g_continuous : Continuous g)
    (h_G : ∀ t, HasDerivAt G (g t) t)
    (h_pointwise : ∀ t ∈ Icc α β,
      p t * M.jerk t + (p' t + q t) * M.acceleration t + (q' t + 1) * M.velocity t ≤ g t) :
    M.position β - M.position α + (p β * M.acceleration β + q β * M.velocity β) -
      (p α * M.acceleration α + q α * M.velocity α) ≤ G β - G α := by
  have h_p_continuous : Continuous p :=
    continuous_iff_continuousAt.mpr fun t => (h_p t).continuousAt
  have h_q_continuous : Continuous q :=
    continuous_iff_continuousAt.mpr fun t => (h_q t).continuousAt
  have h_jerk_integrable : IntervalIntegrable M.jerk volume α β :=
    M.integrable_jerk.mono_set (by
      rw [uIcc_of_le h_order, uIcc_of_le (h_start.trans (h_order.trans h_end))]
      exact Icc_subset_Icc h_start h_end)
  have h_integrable : IntervalIntegrable
      (fun t => p t * M.jerk t + (p' t + q t) * M.acceleration t + (q' t + 1) * M.velocity t)
      volume α β :=
    ((h_jerk_integrable.continuousOn_mul h_p_continuous.continuousOn).add
      (((h_p'_continuous.add h_q_continuous).mul M.continuous_acceleration).intervalIntegrable
        _ _)).add
      (((h_q'_continuous.add continuous_const).mul (continuous_velocity M)).intervalIntegrable
        _ _)
  have h_identity := integral_eq_of_hasDerivAt_off_countable_of_le
    (fun t => p t * M.acceleration t + q t * M.velocity t + M.position t)
    (fun t => p t * M.jerk t + (p' t + q t) * M.acceleration t + (q' t + 1) * M.velocity t)
    h_order M.countable_switches
    ((h_p_continuous.mul M.continuous_acceleration).add
      (h_q_continuous.mul (continuous_velocity M)) |>.add (continuous_position M)).continuousOn
    (fun t h_t => by
      have h_inside : t ∈ Ioo 0 T \ M.switches :=
        ⟨⟨h_start.trans_lt h_t.1.1, h_t.1.2.trans_le h_end⟩, h_t.2⟩
      exact ((((h_p t).mul (M.hasDerivAt_acceleration t h_inside)).add
        ((h_q t).mul (M.hasDerivAt_velocity t))).add (M.hasDerivAt_position t)).congr_deriv
        (by ring))
    h_integrable
  have h_bound := integral_mono_on h_order h_integrable
    (h_g_continuous.intervalIntegrable _ _) h_pointwise
  rw [h_identity, integral_eq_sub_of_hasDerivAt (fun t _ => h_G t)
    (h_g_continuous.intervalIntegrable _ _)] at h_bound
  linarith

variable {M} {V A J : ℝ}

/-- A jerk phase with weight `p = (t - c)² / 2 + k` of sign `σ` and
`q = c - t`. -/
theorem jerk_piece_le (h_limits : WithinLimits M V A J) {α β : ℝ} (h_start : 0 ≤ α)
    (h_order : α ≤ β) (h_end : β ≤ T) (c k σ : ℝ) (h_unit : σ = 1 ∨ σ = -1)
    (h_sign : ∀ t ∈ Icc α β, 0 ≤ σ * ((t - c) ^ 2 / 2 + k)) :
    M.position β - M.position α +
        (((β - c) ^ 2 / 2 + k) * M.acceleration β + (c - β) * M.velocity β) -
        (((α - c) ^ 2 / 2 + k) * M.acceleration α + (c - α) * M.velocity α) ≤
      σ * J * (((β - c) ^ 3 / 6 + k * β) - ((α - c) ^ 3 / 6 + k * α)) := by
  have h_piece := piece_le M h_start h_order h_end
    (p := fun t => (t - c) ^ 2 / 2 + k) (p' := fun t => t - c)
    (q := fun t => c - t) (q' := fun _ => -1)
    (g := fun t => σ * J * ((t - c) ^ 2 / 2 + k))
    (G := fun t => σ * J * ((t - c) ^ 3 / 6 + k * t))
    (fun t => ((((hasDerivAt_id t).sub_const c).pow 2).div_const 2 |>.add_const k).congr_deriv
      (by simp only [id]; ring))
    (fun t => ((hasDerivAt_id t).const_sub c).congr_deriv (by simp))
    (by fun_prop) (by fun_prop) (by fun_prop)
    (fun t => ((((((hasDerivAt_id t).sub_const c).pow 3).div_const 6).add
      ((hasDerivAt_id t).const_mul k)).const_mul (σ * J)).congr_deriv (by simp only [id]; ring))
    (fun t h_t => by
      have h_jerk := abs_le.mp (h_limits.jerk t ⟨h_start.trans h_t.1, h_t.2.trans h_end⟩)
      have h_weight := h_sign t h_t
      rcases h_unit with h_one | h_minus
      · subst h_one
        nlinarith [mul_nonneg (by linarith : (0 : ℝ) ≤ (t - c) ^ 2 / 2 + k)
          (by linarith [h_jerk.2] : (0 : ℝ) ≤ J - M.jerk t)]
      · subst h_minus
        nlinarith [mul_nonneg (by linarith : (0 : ℝ) ≤ -((t - c) ^ 2 / 2 + k))
          (by linarith [h_jerk.1] : (0 : ℝ) ≤ J + M.jerk t)])
  linarith

/-- A phase of constant acceleration with `p = 0` and `q = c - t` of sign
`σ`. -/
theorem hold_piece_le (h_limits : WithinLimits M V A J) {α β : ℝ} (h_start : 0 ≤ α)
    (h_order : α ≤ β) (h_end : β ≤ T) (c σ : ℝ) (h_unit : σ = 1 ∨ σ = -1)
    (h_sign : ∀ t ∈ Icc α β, 0 ≤ σ * (c - t)) :
    M.position β - M.position α + (c - β) * M.velocity β - (c - α) * M.velocity α ≤
      σ * A * ((c * β - β ^ 2 / 2) - (c * α - α ^ 2 / 2)) := by
  have h_piece := piece_le M h_start h_order h_end
    (p := fun _ => 0) (p' := fun _ => 0) (q := fun t => c - t) (q' := fun _ => -1)
    (g := fun t => σ * A * (c - t)) (G := fun t => σ * A * (c * t - t ^ 2 / 2))
    (fun t => hasDerivAt_const t 0)
    (fun t => ((hasDerivAt_id t).const_sub c).congr_deriv (by simp))
    (by fun_prop) (by fun_prop) (by fun_prop)
    (fun t => ((((hasDerivAt_id t).const_mul c).sub ((hasDerivAt_pow 2 t).div_const 2)).const_mul
      (σ * A)).congr_deriv (by norm_num))
    (fun t h_t => by
      have h_acceleration := abs_le.mp
        (h_limits.acceleration t ⟨h_start.trans h_t.1, h_t.2.trans h_end⟩)
      have h_weight := h_sign t h_t
      rcases h_unit with h_one | h_minus
      · subst h_one
        nlinarith [mul_nonneg (by linarith : (0 : ℝ) ≤ c - t)
          (by linarith [h_acceleration.2] : (0 : ℝ) ≤ A - M.acceleration t)]
      · subst h_minus
        nlinarith [mul_nonneg (by linarith : (0 : ℝ) ≤ -(c - t))
          (by linarith [h_acceleration.1] : (0 : ℝ) ≤ A + M.acceleration t)])
  simp only [zero_mul, zero_add] at h_piece
  linarith

/-- A cruise phase: the distance is at most `V` times the duration. -/
theorem cruise_piece_le (h_limits : WithinLimits M V A J) {α β : ℝ} (h_start : 0 ≤ α)
    (h_order : α ≤ β) (h_end : β ≤ T) :
    M.position β - M.position α ≤ V * β - V * α := by
  have h_piece := piece_le M h_start h_order h_end
    (p := fun _ => 0) (p' := fun _ => 0) (q := fun _ => 0) (q' := fun _ => 0)
    (g := fun _ => V) (G := fun t => V * t)
    (fun t => hasDerivAt_const t 0) (fun t => hasDerivAt_const t 0)
    (by fun_prop) (by fun_prop) (by fun_prop)
    (fun t => ((hasDerivAt_id t).const_mul V).congr_deriv (by simp))
    (fun t h_t => by
      have h_velocity := abs_le.mp
        (h_limits.velocity t ⟨h_start.trans h_t.1, h_t.2.trans h_end⟩)
      linarith [h_velocity.2])
  simp only [zero_mul, add_zero, sub_zero] at h_piece
  linarith

-- Each phase discharges its sign condition with `nlinarith`.
set_option maxHeartbeats 1000000 in
/-- The certificate without a cruise phase, before the limits are related:
the bound is linear in `J` and `A`, which `RuckigOptimality.lean` uses when
it tightens the limits of a slowed-down motion. -/
theorem displacement_le_no_cruise (h_limits : WithinLimits M V A J)
    {τ τa : ℝ} (h_jerk_time : 0 < τ) (h_hold : 0 ≤ τa) (h_duration : T = 4 * τ + 2 * τa) :
    M.position T ≤ J * (τ ^ 2 * τa + 2 * τ ^ 3) + A * (τa ^ 2 + 2 * τ * τa) := by
  subst h_duration
  -- The weight `q = c - t` with `c = T / 2` is shared by all five phases.
  have h1 := jerk_piece_le h_limits (α := 0) (β := τ) le_rfl (by linarith) (by linarith)
    (2 * τ + τa) (-(τ - (2 * τ + τa)) ^ 2 / 2) 1 (Or.inl rfl) fun t h_t => by
      nlinarith [h_t.1, h_t.2]
  have h2 := hold_piece_le h_limits (α := τ) (β := τ + τa) (by linarith) (by linarith)
    (by linarith) (2 * τ + τa) 1 (Or.inl rfl) fun t h_t => by nlinarith [h_t.1, h_t.2]
  have h3 := jerk_piece_le h_limits (α := τ + τa) (β := τ + τa + 2 * τ) (by linarith)
    (by linarith) (by linarith) (2 * τ + τa) (-τ ^ 2 / 2) (-1) (Or.inr rfl) fun t h_t => by
      nlinarith [h_t.1, h_t.2]
  have h4 := hold_piece_le h_limits (α := τ + τa + 2 * τ) (β := τ + τa + 2 * τ + τa)
    (by linarith) (by linarith) (by linarith) (2 * τ + τa) (-1) (Or.inr rfl) fun t h_t => by
      nlinarith [h_t.1, h_t.2]
  have h5 := jerk_piece_le h_limits (α := τ + τa + 2 * τ + τa) (β := 4 * τ + 2 * τa)
    (by linarith) (by linarith) le_rfl (2 * τ + τa)
    (-((τ + τa + 2 * τ + τa) - (2 * τ + τa)) ^ 2 / 2) 1 (Or.inl rfl) fun t h_t => by
      nlinarith [h_t.1, h_t.2]
  rw [M.position_start, M.acceleration_start, M.velocity_start] at h1
  rw [M.acceleration_end, M.velocity_end] at h5
  linear_combination h1 + h2 + h3 + h4 + h5

-- Each phase discharges its sign condition with `nlinarith`.
set_option maxHeartbeats 1000000 in
/-- The certificate with a cruise phase, before the limits are related. The
bound is linear in `J`, `A`, and `V`. -/
theorem displacement_le_cruise (h_limits : WithinLimits M V A J)
    {τ τa τv : ℝ} (h_jerk_time : 0 < τ) (h_hold : 0 ≤ τa) (h_cruise : 0 ≤ τv)
    (h_duration : T = 4 * τ + 2 * τa + τv) :
    M.position T ≤ J * (τa * τ ^ 2 + τ ^ 3) + A * (τa ^ 2 + τa * τ) + V * (τv + τ) := by
  subst h_duration
  have h1 := jerk_piece_le h_limits (α := 0) (β := τ) le_rfl (by linarith) (by linarith)
    (3 * τ / 2 + τa) (-(τ - (3 * τ / 2 + τa)) ^ 2 / 2) 1 (Or.inl rfl) fun t h_t => by
      nlinarith [h_t.1, h_t.2]
  have h2 := hold_piece_le h_limits (α := τ) (β := τ + τa) (by linarith) (by linarith)
    (by linarith) (3 * τ / 2 + τa) 1 (Or.inl rfl) fun t h_t => by nlinarith [h_t.1, h_t.2]
  have h3 := jerk_piece_le h_limits (α := τ + τa) (β := 2 * τ + τa) (by linarith)
    (by linarith) (by linarith) (3 * τ / 2 + τa) (-τ ^ 2 / 8) (-1) (Or.inr rfl) fun t h_t => by
      nlinarith [h_t.1, h_t.2]
  have h4 := cruise_piece_le h_limits (α := 2 * τ + τa) (β := 2 * τ + τa + τv) (by linarith)
    (by linarith) (by linarith)
  have h5 := jerk_piece_le h_limits (α := 2 * τ + τa + τv) (β := 3 * τ + τa + τv)
    (by linarith) (by linarith) (by linarith) (5 * τ / 2 + τa + τv) (-τ ^ 2 / 8) (-1)
    (Or.inr rfl) fun t h_t => by nlinarith [h_t.1, h_t.2]
  have h6 := hold_piece_le h_limits (α := 3 * τ + τa + τv) (β := 3 * τ + 2 * τa + τv)
    (by linarith) (by linarith) (by linarith) (5 * τ / 2 + τa + τv) (-1) (Or.inr rfl)
    fun t h_t => by nlinarith [h_t.1, h_t.2]
  have h7 := jerk_piece_le h_limits (α := 3 * τ + 2 * τa + τv) (β := 4 * τ + 2 * τa + τv)
    (by linarith) (by linarith) le_rfl (5 * τ / 2 + τa + τv)
    (-((3 * τ + 2 * τa + τv) - (5 * τ / 2 + τa + τv)) ^ 2 / 2) 1 (Or.inl rfl) fun t h_t => by
      nlinarith [h_t.1, h_t.2]
  rw [M.position_start, M.acceleration_start, M.velocity_start] at h1
  rw [M.acceleration_end, M.velocity_end] at h7
  -- `q` jumps by `τ / 2` where the cruise starts and ends, at speed at most `V`.
  have h_cruise_start : τ / 2 * M.velocity (2 * τ + τa) ≤ τ / 2 * V :=
    mul_le_mul_of_nonneg_left ((le_abs_self _).trans
      (h_limits.velocity _ ⟨by linarith, by linarith⟩)) (by linarith)
  have h_cruise_end : τ / 2 * M.velocity (2 * τ + τa + τv) ≤ τ / 2 * V :=
    mul_le_mul_of_nonneg_left ((le_abs_self _).trans
      (h_limits.velocity _ ⟨by linarith, by linarith⟩)) (by linarith)
  linear_combination h1 + h2 + h3 + h4 + h5 + h6 + h7 + h_cruise_start + h_cruise_end

/-- Regime II: with the acceleration saturated for `τₐ` and jerk phases of
`τ = A / J`, the profile of duration `T = 4 τ + 2 τₐ` covers the most
distance. -/
theorem displacement_le_of_acceleration_saturated (h_limits : WithinLimits M V A J)
    {τ τa : ℝ} (h_jerk_time : 0 < τ) (h_hold : 0 ≤ τa) (h_duration : T = 4 * τ + 2 * τa)
    (h_acceleration_limit : A = J * τ) :
    M.position T ≤ J * τ * (τa + τ) * (τa + 2 * τ) := by
  have h_raw := displacement_le_no_cruise h_limits h_jerk_time h_hold h_duration
  subst h_acceleration_limit
  linear_combination h_raw

/-- Regimes III and IV: with jerk phases of `τ`, acceleration held for `τₐ`,
and cruise at `V = J τ (τ + τₐ)` for `τᵥ`, the profile of duration
`T = 4 τ + 2 τₐ + τᵥ` covers the most distance. Either the acceleration
never saturates (`τₐ = 0`) or it saturates at `A = J τ`, which
`A τₐ = J τ τₐ` states at once. -/
theorem displacement_le_of_velocity_saturated (h_limits : WithinLimits M V A J)
    {τ τa τv : ℝ} (h_jerk_time : 0 < τ) (h_hold : 0 ≤ τa) (h_cruise : 0 ≤ τv)
    (h_duration : T = 4 * τ + 2 * τa + τv) (h_velocity_limit : V = J * τ * (τ + τa))
    (h_acceleration_limit : A * τa = J * τ * τa) :
    M.position T ≤ V * (τv + 2 * τ + τa) := by
  have h_raw := displacement_le_cruise h_limits h_jerk_time h_hold h_cruise h_duration
  subst h_velocity_limit
  linear_combination h_raw + (τ + τa) * h_acceleration_limit

/-- Regime II in closed form: when `T ≥ 4 A / J`, no motion within the
limits covers more than `A T² / 4 - A² T / (2 J)`. -/
theorem displacement_le_acceleration_form (h_limits : WithinLimits M V A J) (h_jerk : 0 < J)
    (h_acceleration : 0 < A) (h_long : 4 * A / J ≤ T) :
    M.position T ≤ A * T ^ 2 / 4 - A ^ 2 * T / (2 * J) := by
  have h_bound := displacement_le_of_acceleration_saturated h_limits (τ := A / J)
    (τa := (T - 4 * A / J) / 2) (by positivity) (by linarith) (by ring) (by field_simp)
  calc M.position T ≤ J * (A / J) * ((T - 4 * A / J) / 2 + A / J) *
        ((T - 4 * A / J) / 2 + 2 * (A / J)) := h_bound
    _ = A * T ^ 2 / 4 - A ^ 2 * T / (2 * J) := by field_simp; ring

/-- Regime III in closed form: no motion within the limits covers more than
`V (T - 2 √(V / J))` when `T ≥ 4 √(V / J)`. -/
theorem displacement_le_velocity_form (h_limits : WithinLimits M V A J) (h_jerk : 0 < J)
    (h_velocity : 0 < V) (h_long : 4 * √(V / J) ≤ T) :
    M.position T ≤ V * (T - 2 * √(V / J)) := by
  have h_root_pos : 0 < √(V / J) := Real.sqrt_pos.mpr (by positivity)
  have h_square : √(V / J) ^ 2 = V / J := Real.sq_sqrt (by positivity)
  have h_bound := displacement_le_of_velocity_saturated h_limits (τ := √(V / J)) (τa := 0)
    (τv := T - 4 * √(V / J)) h_root_pos le_rfl (by linarith) (by ring)
    (by rw [add_zero, mul_assoc, ← sq, h_square]; field_simp) (by ring)
  calc M.position T ≤ V * (T - 4 * √(V / J) + 2 * √(V / J) + 0) := h_bound
    _ = V * (T - 2 * √(V / J)) := by ring

/-- Regime IV in closed form: when `V ≥ A² / J` and `T ≥ 2 V / A + 2 A / J`,
no motion within the limits covers more than `V (T - V / A - A / J)`. -/
theorem displacement_le_velocity_acceleration_form (h_limits : WithinLimits M V A J)
    (h_jerk : 0 < J) (h_acceleration : 0 < A) (h_reachable : A ^ 2 / J ≤ V)
    (h_long : 2 * V / A + 2 * A / J ≤ T) :
    M.position T ≤ V * (T - V / A - A / J) := by
  have h_hold : 0 ≤ V / A - A / J := by
    rw [sub_nonneg, div_le_div_iff₀ h_jerk h_acceleration]
    rw [div_le_iff₀ h_jerk] at h_reachable
    nlinarith
  have h_bound := displacement_le_of_velocity_saturated h_limits (τ := A / J)
    (τa := V / A - A / J) (τv := T - 2 * V / A - 2 * A / J) (by positivity) h_hold
    (by linarith) (by ring) (by field_simp; ring) (by field_simp)
  calc M.position T ≤ V * (T - 2 * V / A - 2 * A / J + 2 * (A / J) + (V / A - A / J)) := h_bound
    _ = V * (T - V / A - A / J) := by ring

end RestToRest

end TimeParam

end
