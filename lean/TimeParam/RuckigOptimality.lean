module

public import Mathlib
public import TimeParam.Synchronization

/-!
# Ruckig's rest-to-rest profile is time-optimal

`RestToRest.lean` proves that no motion within the limits covers more
distance than the seven-phase profile of the same duration. This file builds
that profile and proves that it is a motion within the limits, so Ruckig's
rest-to-rest profile is time-optimal.

The profile has jerk phases of length `τ`, holds the acceleration for `τₐ`,
and cruises for `τᵥ`. Its acceleration is a sum of shifted ramps `(t - c)⁺`,
so its velocity and position are sums of `((t - c)⁺)² / 2` and
`((t - c)⁺)³ / 6`. The profile covers `D = J τ (τ + τₐ) (2 τ + τₐ + τᵥ)` in
`T = 4 τ + 2 τₐ + τᵥ`.

`scurve_time_optimal` closes the argument: a motion that covered `D` sooner
could be slowed down to `T`. Slowing down by `λ > 1` tightens the limits to
`V / λ`, `A / λ²`, and `J / λ³`, and the certificate bound, linear in the
limits, would then give `D ≤ D / λ`.
-/

@[expose] public section

namespace TimeParam

namespace RuckigOptimality

open Set intervalIntegral MeasureTheory Filter Topology

/-- `s⁺`. -/
noncomputable def ramp (s : ℝ) : ℝ := max s 0

/-- The derivative of `ramp` away from `0`. -/
noncomputable def step (s : ℝ) : ℝ := if 0 < s then 1 else 0

/-- `(s⁺)² / 2`. -/
noncomputable def quad (s : ℝ) : ℝ := ramp s ^ 2 / 2

/-- `(s⁺)³ / 6`. -/
noncomputable def cube (s : ℝ) : ℝ := ramp s ^ 3 / 6

theorem ramp_of_nonpos {s : ℝ} (h : s ≤ 0) : ramp s = 0 := max_eq_right h

theorem ramp_of_nonneg {s : ℝ} (h : 0 ≤ s) : ramp s = s := max_eq_left h

/-- A function that agrees with `g` left of `c` and with `h` right of `c`
has their common derivative at `c`. -/
theorem hasDerivAt_of_Iic_Ici {f g h : ℝ → ℝ} {c d : ℝ} (h_left_derivative : HasDerivAt g d c)
    (h_right_derivative : HasDerivAt h d c) (h_left : ∀ t ≤ c, f t = g t)
    (h_right : ∀ t, c ≤ t → f t = h t) : HasDerivAt f d c := by
  have h_within_left : HasDerivWithinAt f d (Iic c) c :=
    h_left_derivative.hasDerivWithinAt.congr (fun t h_t => h_left t h_t) (h_left c le_rfl)
  have h_within_right : HasDerivWithinAt f d (Ici c) c :=
    h_right_derivative.hasDerivWithinAt.congr (fun t h_t => h_right t h_t) (h_right c le_rfl)
  rw [← hasDerivWithinAt_univ, ← Iic_union_Ici]
  exact h_within_left.union h_within_right

/-- A function that equals `g` near a negative `s`, near a positive `s`, or
around `0` on both sides, inherits the derivative. -/
theorem hasDerivAt_of_pieces {f g : ℝ → ℝ} {d : ℝ → ℝ}
    (h_zero : ∀ t ≤ 0, f t = 0) (h_positive : ∀ t, 0 ≤ t → f t = g t)
    (h_g : ∀ t, HasDerivAt g (d t) t) (h_d_zero : d 0 = 0) (s : ℝ) :
    HasDerivAt f (if 0 < s then d s else 0) s := by
  rcases lt_trichotomy s 0 with h_negative | h_origin | h_pos
  · have h_near : f =ᶠ[𝓝 s] fun _ => 0 :=
      (eventually_lt_nhds h_negative).mono fun t h_t => h_zero t (le_of_lt h_t)
    simp only [(not_lt.mpr h_negative.le), ↓reduceIte]
    exact (hasDerivAt_const s (0 : ℝ)).congr_of_eventuallyEq h_near
  · subst h_origin
    simp only [lt_self_iff_false, ↓reduceIte]
    exact hasDerivAt_of_Iic_Ici (hasDerivAt_const 0 (0 : ℝ)) ((h_g 0).congr_deriv h_d_zero) h_zero h_positive
  · have h_near : f =ᶠ[𝓝 s] g :=
      (eventually_gt_nhds h_pos).mono fun t h_t => h_positive t (le_of_lt h_t)
    simp only [h_pos, ↓reduceIte]
    exact (h_g s).congr_of_eventuallyEq h_near

theorem hasDerivAt_quad (s : ℝ) : HasDerivAt quad (ramp s) s := by
  have h_derivative := hasDerivAt_of_pieces (f := quad) (g := fun t => t ^ 2 / 2) (d := id)
    (fun t h_t => by simp [quad, ramp_of_nonpos h_t])
    (fun t h_t => by simp [quad, ramp_of_nonneg h_t])
    (fun t => ((hasDerivAt_pow 2 t).div_const 2).congr_deriv (by simp)) rfl s
  convert h_derivative using 1
  split_ifs with h_pos
  · exact ramp_of_nonneg h_pos.le
  · exact ramp_of_nonpos (not_lt.mp h_pos)

theorem hasDerivAt_cube (s : ℝ) : HasDerivAt cube (quad s) s := by
  have h_derivative := hasDerivAt_of_pieces (f := cube) (g := fun t => t ^ 3 / 6)
    (d := fun t => t ^ 2 / 2)
    (fun t h_t => by simp [cube, ramp_of_nonpos h_t])
    (fun t h_t => by simp [cube, ramp_of_nonneg h_t])
    (fun t => ((hasDerivAt_pow 3 t).div_const 6).congr_deriv (by simp; ring)) (by norm_num) s
  convert h_derivative using 1
  split_ifs with h_pos
  · simp [quad, ramp_of_nonneg h_pos.le]
  · simp [quad, ramp_of_nonpos (not_lt.mp h_pos)]

theorem hasDerivAt_ramp {s : ℝ} (h_away : s ≠ 0) : HasDerivAt ramp (step s) s := by
  rcases h_away.lt_or_gt with h_negative | h_pos
  · have h_near : ramp =ᶠ[𝓝 s] fun _ => 0 :=
      (eventually_lt_nhds h_negative).mono fun t h_t => ramp_of_nonpos (le_of_lt h_t)
    simp only [step, (not_lt.mpr h_negative.le), ↓reduceIte]
    exact (hasDerivAt_const s (0 : ℝ)).congr_of_eventuallyEq h_near
  · have h_near : ramp =ᶠ[𝓝 s] id :=
      (eventually_gt_nhds h_pos).mono fun t h_t => ramp_of_nonneg (le_of_lt h_t)
    simp only [step, h_pos, ↓reduceIte]
    exact (hasDerivAt_id s).congr_of_eventuallyEq h_near

theorem continuous_ramp : Continuous ramp := continuous_id.max continuous_const

theorem monotone_step : Monotone step := by
  intro s t h_order
  unfold step
  by_cases h_s : 0 < s
  · have h_t : 0 < t := h_s.trans_le h_order
    simp [h_s, h_t]
  · by_cases h_t : 0 < t <;> simp [h_s, h_t]

theorem quad_of_nonpos {s : ℝ} (h : s ≤ 0) : quad s = 0 := by simp [quad, ramp_of_nonpos h]
theorem cube_of_nonpos {s : ℝ} (h : s ≤ 0) : cube s = 0 := by simp [cube, ramp_of_nonpos h]
theorem step_of_nonpos {s : ℝ} (h : s ≤ 0) : step s = 0 := by simp [step, not_lt.mpr h]
theorem quad_of_nonneg {s : ℝ} (h : 0 ≤ s) : quad s = s ^ 2 / 2 := by simp [quad, ramp_of_nonneg h]
theorem cube_of_nonneg {s : ℝ} (h : 0 ≤ s) : cube s = s ^ 3 / 6 := by simp [cube, ramp_of_nonneg h]

/-- The seven-phase profile: jerk phases of `τ`, acceleration held for `τₐ`,
and a cruise of `τᵥ`. -/
structure SCurve where
  jerk : ℝ
  jerkTime : ℝ
  holdTime : ℝ
  cruiseTime : ℝ
  jerk_pos : 0 < jerk
  jerkTime_pos : 0 < jerkTime
  holdTime_nonneg : 0 ≤ holdTime
  cruiseTime_nonneg : 0 ≤ cruiseTime

namespace SCurve

variable (S : SCurve)

/-- `w = τ + τₐ`: the acceleration phase starts every jerk pulse pair this
far apart. -/
noncomputable def width : ℝ := S.jerkTime + S.holdTime

/-- `t_d`: the start of the deceleration. -/
noncomputable def decelStart : ℝ := S.width + S.jerkTime + S.cruiseTime

/-- `T = 4 τ + 2 τₐ + τᵥ`. -/
noncomputable def duration : ℝ := S.decelStart + S.width + S.jerkTime

/-- `D = J τ (τ + τₐ) (2 τ + τₐ + τᵥ)`. -/
noncomputable def distance : ℝ :=
  S.jerk * S.jerkTime * (S.jerkTime + S.holdTime) *
    (2 * S.jerkTime + S.holdTime + S.cruiseTime)

/-- `b (s - c) - b (s - c - τ)`: one jerk pulse integrated through `b`. -/
noncomputable def pair (b : ℝ → ℝ) (c s : ℝ) : ℝ := b (s - c) - b (s - c - S.jerkTime)

/-- The profile quantity whose jerk-level building block is `b`. -/
noncomputable def profile (b : ℝ → ℝ) (t : ℝ) : ℝ :=
  S.jerk * (S.pair b 0 t - S.pair b S.width t - S.pair b S.decelStart t +
    S.pair b (S.decelStart + S.width) t)

theorem width_ge : S.jerkTime ≤ S.width := by
  unfold width; linarith [S.holdTime_nonneg]

theorem decelStart_ge : S.width + S.jerkTime ≤ S.decelStart := by
  unfold decelStart; linarith [S.cruiseTime_nonneg]

theorem hasDerivAt_pair {b b' : ℝ → ℝ} {c t : ℝ} (h_first : HasDerivAt b (b' (t - c)) (t - c))
    (h_second : HasDerivAt b (b' (t - c - S.jerkTime)) (t - c - S.jerkTime)) :
    HasDerivAt (S.pair b c) (S.pair b' c t) t := by
  have h_inner := (hasDerivAt_id t).sub_const c
  have h_one := h_first.comp t h_inner
  have h_two := h_second.comp t (h_inner.sub_const S.jerkTime)
  exact (h_one.sub h_two).congr_deriv (by simp [pair])

theorem hasDerivAt_profile {b b' : ℝ → ℝ} {t : ℝ}
    (h_pairs : ∀ c ∈ ({0, S.width, S.decelStart, S.decelStart + S.width} : Set ℝ),
      HasDerivAt (S.pair b c) (S.pair b' c t) t) :
    HasDerivAt (S.profile b) (S.profile b' t) t := by
  have h_sum := (((h_pairs 0 (by simp)).sub (h_pairs S.width (by simp))).sub
    (h_pairs S.decelStart (by simp))).add (h_pairs (S.decelStart + S.width) (by simp))
  exact h_sum.const_mul S.jerk

theorem hasDerivAt_profile_of_everywhere {b b' : ℝ → ℝ} (h_b : ∀ s, HasDerivAt b (b' s) s)
    (t : ℝ) : HasDerivAt (S.profile b) (S.profile b' t) t :=
  S.hasDerivAt_profile fun _ _ => S.hasDerivAt_pair (h_b _) (h_b _)

/-- The switch times, where the jerk jumps. -/
noncomputable def switches : Set ℝ :=
  {0, 0 + S.jerkTime, S.width, S.width + S.jerkTime, S.decelStart, S.decelStart + S.jerkTime,
    S.decelStart + S.width, S.decelStart + S.width + S.jerkTime}

theorem hasDerivAt_acceleration {t : ℝ} (h_t : t ∉ S.switches) :
    HasDerivAt (S.profile ramp) (S.profile step t) t := by
  refine S.hasDerivAt_profile fun c h_c => S.hasDerivAt_pair (hasDerivAt_ramp ?_)
    (hasDerivAt_ramp ?_)
  all_goals
    intro h_zero
    apply h_t
    simp only [switches, Set.mem_insert_iff, Set.mem_singleton_iff] at h_c ⊢
    rcases h_c with h_c | h_c | h_c | h_c <;> subst h_c <;>
      first
      | (left; linarith)
      | (right; left; linarith)
      | (right; right; left; linarith)
      | (right; right; right; left; linarith)
      | (right; right; right; right; left; linarith)
      | (right; right; right; right; right; left; linarith)
      | (right; right; right; right; right; right; left; linarith)
      | (right; right; right; right; right; right; right; linarith)

theorem profile_eq_zero_of_nonpos {b : ℝ → ℝ} (h_zero : ∀ s ≤ 0, b s = 0) {t : ℝ}
    (h_early : t ≤ 0) : S.profile b t = 0 := by
  have h_jerk := S.jerkTime_pos
  have h_width := S.width_ge
  have h_decel := S.decelStart_ge
  unfold profile pair
  rw [h_zero (t - 0) (by linarith), h_zero (t - 0 - S.jerkTime) (by linarith),
    h_zero (t - S.width) (by linarith), h_zero (t - S.width - S.jerkTime) (by linarith),
    h_zero (t - S.decelStart) (by linarith), h_zero (t - S.decelStart - S.jerkTime) (by linarith),
    h_zero (t - (S.decelStart + S.width)) (by linarith),
    h_zero (t - (S.decelStart + S.width) - S.jerkTime) (by linarith)]
  ring

theorem profile_eq_of_nonneg {b φ : ℝ → ℝ} (h_poly : ∀ s, 0 ≤ s → b s = φ s) {t : ℝ}
    (h_late : S.duration ≤ t) : S.profile b t = S.profile φ t := by
  have h_jerk := S.jerkTime_pos
  have h_width := S.width_ge
  have h_decel := S.decelStart_ge
  unfold duration at h_late
  unfold profile pair
  rw [h_poly (t - 0) (by linarith), h_poly (t - 0 - S.jerkTime) (by linarith),
    h_poly (t - S.width) (by linarith), h_poly (t - S.width - S.jerkTime) (by linarith),
    h_poly (t - S.decelStart) (by linarith), h_poly (t - S.decelStart - S.jerkTime) (by linarith),
    h_poly (t - (S.decelStart + S.width)) (by linarith),
    h_poly (t - (S.decelStart + S.width) - S.jerkTime) (by linarith)]

/-- The profile as a rest-to-rest motion of duration `T`. -/
noncomputable def motion : RestToRest.Motion S.duration where
  position := S.profile cube
  velocity := S.profile quad
  acceleration := S.profile ramp
  jerk := S.profile step
  switches := S.switches
  countable_switches := by simp [switches]
  hasDerivAt_position := S.hasDerivAt_profile_of_everywhere hasDerivAt_cube
  hasDerivAt_velocity := S.hasDerivAt_profile_of_everywhere hasDerivAt_quad
  continuous_acceleration := by
    have h_pair : ∀ c, Continuous (S.pair ramp c) := fun c =>
      (continuous_ramp.comp (continuous_id.sub continuous_const)).sub
        (continuous_ramp.comp ((continuous_id.sub continuous_const).sub continuous_const))
    exact continuous_const.mul ((((h_pair 0).sub (h_pair _)).sub (h_pair _)).add (h_pair _))
  hasDerivAt_acceleration t h_t := S.hasDerivAt_acceleration h_t.2
  integrable_jerk := by
    have h_shifted : ∀ c, IntervalIntegrable (fun t => step (t - c)) volume 0 S.duration :=
      fun c => (monotone_step.comp (f := fun t : ℝ => t - c)
        fun _ _ h => sub_le_sub_right h c).intervalIntegrable
    have h_pair : ∀ c, IntervalIntegrable (S.pair step c) volume 0 S.duration := fun c =>
      (h_shifted c).sub (by simpa [sub_sub] using h_shifted (c + S.jerkTime))
    exact ((((h_pair 0).sub (h_pair _)).sub (h_pair _)).add (h_pair _)).const_mul S.jerk
  position_start := S.profile_eq_zero_of_nonpos (fun _ h => cube_of_nonpos h) le_rfl
  velocity_start := S.profile_eq_zero_of_nonpos (fun _ h => quad_of_nonpos h) le_rfl
  velocity_end := by
    rw [S.profile_eq_of_nonneg (φ := fun s => s ^ 2 / 2) (fun _ h => quad_of_nonneg h) le_rfl]
    unfold profile pair duration decelStart width
    ring
  acceleration_start := S.profile_eq_zero_of_nonpos (fun _ h => ramp_of_nonpos h) le_rfl
  acceleration_end := by
    rw [S.profile_eq_of_nonneg (b := ramp) (φ := fun s => s) (fun _ h => ramp_of_nonneg h) le_rfl]
    unfold profile pair duration decelStart width
    ring

theorem motion_position_end : S.motion.position S.duration = S.distance := by
  show S.profile cube S.duration = S.distance
  rw [S.profile_eq_of_nonneg (φ := fun s => s ^ 3 / 6) (fun _ h => cube_of_nonneg h) le_rfl]
  unfold profile pair duration decelStart width distance
  ring

/-- One integrated jerk pulse, `ramp u - ramp (u - τ)`, lies in `[0, τ]`. -/
theorem ramp_pulse_bounds (u : ℝ) :
    0 ≤ ramp u - ramp (u - S.jerkTime) ∧ ramp u - ramp (u - S.jerkTime) ≤ S.jerkTime := by
  have h_jerk := S.jerkTime_pos
  simp only [ramp, max_def]
  split_ifs <;> constructor <;> linarith

/-- A later pulse has integrated less at any time. -/
theorem pair_ramp_le {c c' t : ℝ} (h_order : c' ≤ c) :
    S.pair ramp c t ≤ S.pair ramp c' t := by
  have h_jerk := S.jerkTime_pos
  simp only [pair, ramp, max_def]
  split_ifs <;> linarith

theorem pair_ramp_bounds (c t : ℝ) : 0 ≤ S.pair ramp c t ∧ S.pair ramp c t ≤ S.jerkTime :=
  S.ramp_pulse_bounds (t - c)

/-- `R u = quad u - quad (u - τ)`, the velocity gained from one pulse. -/
noncomputable def pulseVelocity (u : ℝ) : ℝ := quad u - quad (u - S.jerkTime)

theorem hasDerivAt_pulseVelocity (u : ℝ) :
    HasDerivAt S.pulseVelocity (ramp u - ramp (u - S.jerkTime)) u := by
  have h_shifted := (hasDerivAt_quad (u - S.jerkTime)).comp u
    ((hasDerivAt_id u).sub_const S.jerkTime)
  exact ((hasDerivAt_quad u).sub h_shifted).congr_deriv (by simp)

theorem monotone_pulseVelocity : Monotone S.pulseVelocity :=
  monotone_of_deriv_nonneg (fun u => (S.hasDerivAt_pulseVelocity u).differentiableAt)
    fun u => by rw [(S.hasDerivAt_pulseVelocity u).deriv]; exact (S.ramp_pulse_bounds u).1

/-- The velocity gained from one pulse grows at most at rate `τ`. -/
theorem pulseVelocity_sub_le {u u' : ℝ} (h_order : u' ≤ u) :
    S.pulseVelocity u - S.pulseVelocity u' ≤ S.jerkTime * (u - u') := by
  have h_derivative : ∀ s, HasDerivAt (fun s => S.jerkTime * s - S.pulseVelocity s)
      (S.jerkTime - (ramp s - ramp (s - S.jerkTime))) s := fun s =>
    (((hasDerivAt_id s).const_mul S.jerkTime).sub (S.hasDerivAt_pulseVelocity s)).congr_deriv
      (by simp)
  have h_monotone : Monotone fun s => S.jerkTime * s - S.pulseVelocity s :=
    monotone_of_deriv_nonneg (fun s => (h_derivative s).differentiableAt) fun s => by
      rw [(h_derivative s).deriv]
      linarith [(S.ramp_pulse_bounds s).2]
  have := h_monotone h_order
  simp only at this
  linarith

/-- The four pulses never overlap, so the jerk is `0` or `±J`. -/
theorem abs_jerk_profile_le (t : ℝ) : |S.profile step t| ≤ S.jerk := by
  have h_jerk := S.jerkTime_pos
  have h_width := S.width_ge
  have h_decel := S.decelStart_ge
  have h_positive := S.jerk_pos
  unfold profile pair step
  rw [abs_mul, abs_of_pos h_positive]
  refine mul_le_of_le_one_right h_positive.le ?_
  split_ifs <;> norm_num <;> linarith

theorem abs_acceleration_profile_le (t : ℝ) :
    |S.profile ramp t| ≤ S.jerk * S.jerkTime := by
  have h_width := S.width_ge
  have h_decel := S.decelStart_ge
  have h_first := S.pair_ramp_le (t := t) (c := S.width) (c' := 0) (by linarith [S.jerkTime_pos])
  have h_second := S.pair_ramp_le (t := t) (c := S.decelStart + S.width) (c' := S.decelStart)
    (by linarith [S.jerkTime_pos])
  have h_bounds := fun c => S.pair_ramp_bounds c t
  unfold profile
  rw [abs_mul, abs_of_pos S.jerk_pos]
  refine mul_le_mul_of_nonneg_left (abs_le.mpr ⟨?_, ?_⟩) S.jerk_pos.le
  · linarith [(h_bounds 0).1, (h_bounds S.width).1, (h_bounds S.decelStart).2,
      (h_bounds (S.decelStart + S.width)).1]
  · linarith [(h_bounds 0).2, (h_bounds S.width).1, (h_bounds S.decelStart).1,
      (h_bounds (S.decelStart + S.width)).1]

theorem abs_velocity_profile_le (t : ℝ) :
    |S.profile quad t| ≤ S.jerk * S.jerkTime * S.width := by
  have h_width := S.width_ge
  have h_decel := S.decelStart_ge
  have h_pair : ∀ c, S.pair quad c t = S.pulseVelocity (t - c) := fun c => rfl
  -- Each pair of pulses adds between `0` and `τ w` of velocity.
  have h_bracket : ∀ c, 0 ≤ S.pulseVelocity (t - c) - S.pulseVelocity (t - (c + S.width)) ∧
      S.pulseVelocity (t - c) - S.pulseVelocity (t - (c + S.width)) ≤
        S.jerkTime * S.width := fun c => by
    have h_order : t - (c + S.width) ≤ t - c := by linarith [S.jerkTime_pos]
    refine ⟨sub_nonneg.mpr (S.monotone_pulseVelocity h_order), ?_⟩
    have := S.pulseVelocity_sub_le h_order
    have h_gap : t - c - (t - (c + S.width)) = S.width := by ring
    rwa [h_gap] at this
  have h_zero := h_bracket 0
  have h_decel_bracket := h_bracket S.decelStart
  rw [zero_add] at h_zero
  unfold profile
  rw [h_pair, h_pair, h_pair, h_pair, abs_mul, abs_of_pos S.jerk_pos, mul_assoc]
  refine mul_le_mul_of_nonneg_left (abs_le.mpr ⟨by linarith, by linarith⟩) S.jerk_pos.le

/-- The profile stays within any limits at least as large as its peaks. -/
theorem motion_withinLimits {V A J : ℝ} (h_velocity : S.jerk * S.jerkTime * S.width ≤ V)
    (h_acceleration : S.jerk * S.jerkTime ≤ A) (h_jerk : S.jerk ≤ J) :
    RestToRest.WithinLimits S.motion V A J :=
  ⟨fun t _ => (S.abs_velocity_profile_le t).trans h_velocity,
    fun t _ => (S.abs_acceleration_profile_le t).trans h_acceleration,
    fun t _ => (S.abs_jerk_profile_le t).trans h_jerk⟩

end SCurve

/-- Slowing a motion down by `λ` divides its limits by `λ`, `λ²`, and
`λ³`. -/
theorem slowDown_withinLimits_scaled {T : ℝ} {M : RestToRest.Motion T} {V A J scale : ℝ}
    (h_scale : 1 ≤ scale) (h_limits : RestToRest.WithinLimits M V A J) :
    RestToRest.WithinLimits (M.slowDown scale h_scale) (V / scale) (A / scale ^ 2)
      (J / scale ^ 3) := by
  have h_scale_pos : 0 < scale := lt_of_lt_of_le one_pos h_scale
  have h_inside : ∀ t ∈ Icc 0 (scale * T), scale⁻¹ * t ∈ Icc 0 T := fun t h_t =>
    ⟨by have := h_t.1; positivity, by rw [inv_mul_le_iff₀ h_scale_pos]; exact h_t.2⟩
  have h_scaled : ∀ (value limit : ℝ) (n : ℕ), |value| ≤ limit →
      |value / scale ^ n| ≤ limit / scale ^ n := fun value limit n h_value => by
    rw [abs_div, abs_of_pos (pow_pos h_scale_pos n)]
    exact div_le_div_of_nonneg_right h_value (pow_pos h_scale_pos n).le
  refine ⟨fun t h_t => ?_, fun t h_t => ?_, fun t h_t => ?_⟩
  · have h_velocity := h_scaled _ _ 1 (h_limits.velocity _ (h_inside t h_t))
    simp only [pow_one] at h_velocity
    exact h_velocity
  · exact h_scaled _ _ 2 (h_limits.acceleration _ (h_inside t h_t))
  · exact h_scaled _ _ 3 (h_limits.jerk _ (h_inside t h_t))

namespace SCurve

variable (S : SCurve)

theorem distance_pos : 0 < S.distance := by
  unfold distance
  have := S.jerk_pos
  have := S.jerkTime_pos
  have := S.holdTime_nonneg
  have := S.cruiseTime_nonneg
  positivity

/-- Ruckig's rest-to-rest profile is time-optimal. The profile saturates
the acceleration limit whenever it holds the acceleration (`τₐ > 0` forces
`A = J τ`) and the velocity limit whenever it cruises (`τᵥ > 0` forces
`V = J τ (τ + τₐ)`). Every motion within the same limits that covers the same
distance takes at least as long. -/
theorem scurve_time_optimal {V A : ℝ} (h_velocity : S.jerk * S.jerkTime * S.width ≤ V)
    (h_acceleration : S.jerk * S.jerkTime ≤ A)
    (h_acceleration_saturated : A * S.holdTime = S.jerk * S.jerkTime * S.holdTime)
    (h_velocity_saturated : V * S.cruiseTime = S.jerk * S.jerkTime * S.width * S.cruiseTime)
    {T' : ℝ} (M : RestToRest.Motion T') (h_limits : RestToRest.WithinLimits M V A S.jerk)
    (h_distance : M.position T' = S.distance) (h_time : 0 < T') : S.duration ≤ T' := by
  by_contra h_faster
  push Not at h_faster
  set scale := S.duration / T' with h_scale_def
  have h_scale : 1 < scale := by rw [h_scale_def, one_lt_div h_time]; exact h_faster
  have h_scale_pos : 0 < scale := zero_lt_one.trans h_scale
  have h_slow_duration : scale * T' = S.duration := by rw [h_scale_def]; field_simp
  set slow := M.slowDown scale h_scale.le
  have h_slow_limits := slowDown_withinLimits_scaled h_scale.le h_limits
  have h_slow_distance : slow.position (scale * T') = S.distance := by
    rw [RestToRest.Motion.slowDown_position_end, h_distance]
  have h_jerk := S.jerk_pos
  have h_tau := S.jerkTime_pos
  have h_hold := S.holdTime_nonneg
  have h_cruise := S.cruiseTime_nonneg
  have h_A : 0 ≤ A := by nlinarith
  have h_V : 0 ≤ V := le_trans (by unfold width; positivity) h_velocity
  -- Dividing by `λ²` or `λ³` shrinks at least as much as dividing by `λ`.
  have h_shrink : ∀ (limit amount : ℝ) (n : ℕ), 0 ≤ limit → 0 ≤ amount → 1 ≤ n →
      limit / scale ^ n * amount ≤ limit / scale * amount := fun limit amount n h_l h_a h_n => by
    refine mul_le_mul_of_nonneg_right (div_le_div_of_nonneg_left h_l h_scale_pos ?_) h_a
    calc scale = scale ^ 1 := (pow_one _).symm
      _ ≤ scale ^ n := pow_le_pow_right₀ h_scale.le h_n
  have h_smaller : S.distance / scale < S.distance := div_lt_self S.distance_pos h_scale
  rcases h_cruise.eq_or_lt with h_no_cruise | h_cruising
  · have h_bound := RestToRest.displacement_le_no_cruise h_slow_limits h_tau h_hold
      (by rw [h_slow_duration]; unfold duration decelStart width; rw [← h_no_cruise]; ring)
    rw [h_slow_distance] at h_bound
    have h_first := h_shrink S.jerk (S.jerkTime ^ 2 * S.holdTime + 2 * S.jerkTime ^ 3) 3
      h_jerk.le (by positivity) (by norm_num)
    have h_second := h_shrink A (S.holdTime ^ 2 + 2 * S.jerkTime * S.holdTime) 2
      h_A (by positivity) (by norm_num)
    have h_exact : S.jerk / scale * (S.jerkTime ^ 2 * S.holdTime + 2 * S.jerkTime ^ 3) +
        A / scale * (S.holdTime ^ 2 + 2 * S.jerkTime * S.holdTime) = S.distance / scale := by
      unfold distance
      rw [← h_no_cruise]
      field_simp
      linear_combination (S.holdTime + 2 * S.jerkTime) * h_acceleration_saturated
    linarith
  · have h_velocity_exact : V = S.jerk * S.jerkTime * S.width :=
      mul_right_cancel₀ h_cruising.ne' h_velocity_saturated
    have h_bound := RestToRest.displacement_le_cruise h_slow_limits h_tau h_hold h_cruise
      (by rw [h_slow_duration]; unfold duration decelStart width; ring)
    rw [h_slow_distance] at h_bound
    have h_first := h_shrink S.jerk (S.holdTime * S.jerkTime ^ 2 + S.jerkTime ^ 3) 3
      h_jerk.le (by positivity) (by norm_num)
    have h_second := h_shrink A (S.holdTime ^ 2 + S.holdTime * S.jerkTime) 2
      h_A (by positivity) (by norm_num)
    have h_exact : S.jerk / scale * (S.holdTime * S.jerkTime ^ 2 + S.jerkTime ^ 3) +
        A / scale * (S.holdTime ^ 2 + S.holdTime * S.jerkTime) +
        V / scale * (S.cruiseTime + S.jerkTime) = S.distance / scale := by
      unfold distance
      rw [h_velocity_exact]
      unfold width
      field_simp
      linear_combination (S.holdTime + S.jerkTime) * h_acceleration_saturated
    linarith

end SCurve

end RuckigOptimality

end TimeParam

end
