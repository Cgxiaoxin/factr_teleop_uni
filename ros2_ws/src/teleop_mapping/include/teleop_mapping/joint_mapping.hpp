#pragma once
#include <array>
#include <optional>
#include <cstddef>

namespace teleop_mapping {
class JointMapping {
 public:
  using JointArray = std::array<double, 7>;
  static bool validate_target(
      const JointArray &target, const JointArray &minimum,
      const JointArray &maximum);
  // First 0-based joint index that is non-finite or outside [min, max].
  static std::optional<std::size_t> first_invalid_joint(
      const JointArray &target, const JointArray &minimum,
      const JointArray &maximum);
  static std::optional<std::size_t> first_non_finite(const JointArray &target);
  // Per-joint clamp to [min, max]. Non-finite values are left unchanged.
  static JointArray clamp_to_limits(
      const JointArray &target, const JointArray &minimum,
      const JointArray &maximum);
  static JointArray apply_joint_mapping(
      const JointArray &leader, const std::array<int, 7> &joint_order,
      const JointArray &signs, const JointArray &offsets);
  // Relative teleop: follower_ref + sign * (unwrapped_leader - leader_cont_ref)
  // per joint. leader_prev / leader_continuous track a continuous (unwrapped)
  // leader angle so that a 2*pi representation jump (leader J1/J3 crossing
  // +-pi) becomes a small delta instead of a spurious full-turn command.
  // leader_continuous is advanced in place; leader_prev is the previous raw
  // reported frame. Caller must keep both per-arm across frames.
  static JointArray apply_relative_joint_mapping(
      const JointArray &leader_now, const JointArray &leader_prev,
      JointArray &leader_continuous, const JointArray &leader_cont_ref,
      const JointArray &follower_ref, const std::array<int, 7> &joint_order,
      const JointArray &signs);
  // Effective relative offset in follower frame:
  //   o_eff[out] = follower_ref[out] - signs[out] * leader_cont_ref[src]
  // Absolute calibration target is typically the configured joint offsets.
  static JointArray effective_offset(
      const JointArray &follower_ref, const JointArray &leader_cont_ref,
      const std::array<int, 7> &joint_order, const JointArray &signs);
  // Soft position compression near follower limits (C1 at the soft edge):
  // q = a + δ·tanh((r-a)/δ) for r beyond a = Fmax-δ (symmetric on min).
  static JointArray soft_compress(
      const JointArray &raw, const JointArray &minimum,
      const JointArray &maximum, double delta);
  // Bounded leash: if raw target exceeds [Fmin-Λ, Fmax+Λ], drag o via follower_ref
  // so r stays at the leash end. Freezes further o growth when |o-o_cal|>o_max.
  // Returns true if any joint was leashed or frozen.
  static bool apply_bounded_leash(
      JointArray &raw_target, JointArray &follower_ref,
      const JointArray &leader_cont_ref, const std::array<int, 7> &joint_order,
      const JointArray &signs, const JointArray &minimum,
      const JointArray &maximum, const JointArray &o_cal, double lambda,
      double o_max);
  // Slowly nudge o_eff → o_cal by adjusting follower_ref (follower moves without
  // leader motion). rate_limit[i] is max |Δo| this cycle. Skips joints where the
  // nudge would increase soft-limit compression (admission).
  static bool apply_offset_resync(
      JointArray &follower_ref, const JointArray &leader_cont_ref,
      const std::array<int, 7> &joint_order, const JointArray &signs,
      const JointArray &o_cal, const JointArray &q_target,
      const JointArray &minimum, const JointArray &maximum,
      const JointArray &rate_limit, double soft_delta);
  // Per-joint clutch: if desired[i] was clamped, absorb that joint's leader
  // travel (re-baseline the continuous leader reference) so reversing does not
  // chase accumulated error. Other joints unchanged.
  static bool clutch_saturated_joints(
      const JointArray &desired, const JointArray &clamped,
      const JointArray &leader_continuous, JointArray &leader_cont_ref,
      JointArray &follower_ref, const std::array<int, 7> &joint_order);
  static bool delta_was_limited(
      const JointArray &desired, const JointArray &limited);
  static JointArray limit_delta(
      const JointArray &desired, const JointArray &previous,
      double max_delta_per_cycle);
};
}
