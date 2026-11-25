module

public import Mathlib

/-!
# Limits at waypoints do not bound a quintic segment

IPTP checks velocity and acceleration limits only at the waypoints. ROS
controllers then join consecutive waypoints with a quintic polynomial that
matches position, velocity, and acceleration at both ends.

This file gives a segment whose end states satisfy `|v| ≤ 1` and `|a| ≤ 1`,
but whose acceleration reaches `36/25` inside the segment. The segment moves
one joint from rest at `0` to rest at `1` in 2 seconds.
-/

@[expose] public section

namespace TimeParam

open Polynomial

/-- The quintic segment with the boundary states described above. -/
noncomputable def restToRestQuintic : ℝ[X] :=
  C (5 / 4) * X ^ 3 - C (15 / 16) * X ^ 4 + C (3 / 16) * X ^ 5

noncomputable def quinticVelocity : ℝ[X] := derivative restToRestQuintic

noncomputable def quinticAcceleration : ℝ[X] := derivative quinticVelocity

theorem restToRestQuintic_positions :
    restToRestQuintic.eval 0 = 0 ∧ restToRestQuintic.eval 2 = 1 := by
  constructor <;> norm_num [restToRestQuintic]

theorem restToRestQuintic_velocities :
    quinticVelocity.eval 0 = 0 ∧ quinticVelocity.eval 2 = 0 := by
  constructor <;> norm_num [quinticVelocity, restToRestQuintic]

theorem restToRestQuintic_accelerations :
    quinticAcceleration.eval 0 = 0 ∧ quinticAcceleration.eval 2 = 0 := by
  constructor <;> norm_num [quinticAcceleration, quinticVelocity, restToRestQuintic]

/-- The velocity stays within the limit everywhere, so only the acceleration
limit breaks. The velocity equals `(15 / 16) (t (2 - t))²`. -/
theorem quinticVelocity_within_limit (t : ℝ) (h_time : t ∈ Set.Icc (0 : ℝ) 2) :
    |quinticVelocity.eval t| ≤ 1 := by
  have h_factored : quinticVelocity.eval t = 15 / 16 * (t * (2 - t)) ^ 2 := by
    simp [quinticVelocity, restToRestQuintic]
    ring
  have h_product_nonneg : 0 ≤ t * (2 - t) := mul_nonneg h_time.1 (by linarith [h_time.2])
  have h_product_le_one : t * (2 - t) ≤ 1 := by nlinarith [sq_nonneg (t - 1)]
  rw [h_factored, abs_of_nonneg (by positivity)]
  nlinarith

theorem quinticAcceleration_exceeds_limit :
    quinticAcceleration.eval (2 / 5) = 36 / 25 := by
  simp [quinticAcceleration, quinticVelocity, restToRestQuintic]
  norm_num

/-- A segment whose end states satisfy the limits can still violate the
acceleration limit between them. -/
theorem waypoint_limits_do_not_bound_segment :
    ∃ t ∈ Set.Icc (0 : ℝ) 2,
      |quinticAcceleration.eval 0| ≤ 1 ∧ |quinticAcceleration.eval 2| ≤ 1 ∧
        1 < |quinticAcceleration.eval t| := by
  refine ⟨2 / 5, ⟨by norm_num, by norm_num⟩, ?_, ?_, ?_⟩
  · rw [restToRestQuintic_accelerations.1]
    norm_num
  · rw [restToRestQuintic_accelerations.2]
    norm_num
  · rw [quinticAcceleration_exceeds_limit]
    norm_num

end TimeParam

end
