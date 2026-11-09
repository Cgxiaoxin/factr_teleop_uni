#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include "teleop_mapping/joint_mapping.hpp"
using teleop_mapping::JointMapping;

namespace {

constexpr std::array<int, 7> kOrder{0, 1, 2, 3, 4, 5, 6};
constexpr JointMapping::JointArray kJ4NegSigns{
    1.0, 1.0, 1.0, -1.0, 1.0, 1.0, 1.0};
constexpr JointMapping::JointArray kMin{
    -3.1067, -2.0944, -3.1067, -2.5307, -3.1067, -1.0472, -1.5708};
constexpr JointMapping::JointArray kMax{
    3.1067, 2.0944, 3.1067, 1.0472, 3.1067, 1.0472, 1.5708};

// Relative mapping requires per-frame continuous-unwrap state. This helper
// advances one frame and updates prev for the caller, mirroring handle_command.
JointMapping::JointArray map_frame(
    const JointMapping::JointArray &leader_now, JointMapping::JointArray &leader_prev,
    JointMapping::JointArray &leader_continuous,
    const JointMapping::JointArray &leader_cont_ref,
    const JointMapping::JointArray &follower_ref) {
  const auto mapped = JointMapping::apply_relative_joint_mapping(
      leader_now, leader_prev, leader_continuous, leader_cont_ref,
      follower_ref, kOrder, kJ4NegSigns);
  leader_prev = leader_now;
  return mapped;
}

}  // namespace

TEST(JointMapping, RelativeEntryKeepsFollowerPoseDespiteLeaderResidual) {
  JointMapping::JointArray leader_prev{0.04, -0.03, 0.02, 0.01, -0.02, 0.03, -0.04};
  auto continuous = leader_prev;
  const auto leader_ref = leader_prev;
  const JointMapping::JointArray follower_ref{0.0, -0.5, 0.0, -1.0, 0.3, -0.5, 0.2};
  const auto mapped = JointMapping::apply_relative_joint_mapping(
      leader_prev, leader_prev, continuous, leader_ref, follower_ref,
      kOrder, kJ4NegSigns);
  EXPECT_EQ(mapped, follower_ref);
}

TEST(JointMapping, ClutchLeavesRefsUnchangedWhenInsideLimits) {
  const JointMapping::JointArray desired{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  const auto clamped = JointMapping::clamp_to_limits(desired, kMin, kMax);
  JointMapping::JointArray leader_continuous = desired;
  JointMapping::JointArray leader_cont_ref{};
  JointMapping::JointArray follower_ref = desired;
  const auto cont_ref_before = leader_cont_ref;
  const auto follower_ref_before = follower_ref;

  EXPECT_FALSE(JointMapping::clutch_saturated_joints(
      desired, clamped, leader_continuous, leader_cont_ref, follower_ref,
      kOrder));
  EXPECT_EQ(leader_cont_ref, cont_ref_before);
  EXPECT_EQ(follower_ref, follower_ref_before);
}

TEST(JointMapping, ClutchAbsorbsOnlySaturatedJoint) {
  JointMapping::JointArray leader_prev{};
  JointMapping::JointArray leader_continuous{};
  JointMapping::JointArray leader_cont_ref{};
  JointMapping::JointArray follower_ref{};
  JointMapping::JointArray leader_now{0.1, 0.2, 0.3, -0.5, 0.5, 0.6, 0.7};
  const auto desired = map_frame(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref);
  // sign[3]=-1, leader J4 -0.5 → desired J4 = +0.5, inside URDF max 1.0472.
  EXPECT_NEAR(desired[3], 0.5, 1e-12);

  leader_now[3] = -2.6;
  const auto desired_out = map_frame(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref);
  EXPECT_GT(desired_out[3], kMax[3]);
  const auto clamped =
      JointMapping::clamp_to_limits(desired_out, kMin, kMax);
  EXPECT_NEAR(clamped[3], kMax[3], 1e-12);
  EXPECT_NEAR(clamped[0], desired_out[0], 1e-12);

  EXPECT_TRUE(JointMapping::clutch_saturated_joints(
      desired_out, clamped, leader_continuous, leader_cont_ref, follower_ref,
      kOrder));
  EXPECT_NEAR(leader_cont_ref[3], leader_continuous[3], 1e-12);
  EXPECT_NEAR(follower_ref[3], kMax[3], 1e-12);
  EXPECT_NEAR(leader_cont_ref[0], 0.0, 1e-12);
  EXPECT_NEAR(follower_ref[0], 0.0, 1e-12);
}

TEST(JointMapping, ClutchPreventsChaseWhenLeaderReversesFromSaturation) {
  JointMapping::JointArray leader_prev{};
  JointMapping::JointArray leader_continuous{};
  JointMapping::JointArray leader_cont_ref{};
  JointMapping::JointArray follower_ref{};
  JointMapping::JointArray leader_now{};

  // Drive J4 into follower +limit via sign=-1 (leader more negative).
  leader_now[3] = -3.0;
  auto desired = map_frame(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref);
  auto clamped = JointMapping::clamp_to_limits(desired, kMin, kMax);
  ASSERT_TRUE(JointMapping::clutch_saturated_joints(
      desired, clamped, leader_continuous, leader_cont_ref, follower_ref,
      kOrder));

  // Keep pushing further: still glued to the limit, no extra error.
  leader_now[3] = -3.2;
  desired = map_frame(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref);
  clamped = JointMapping::clamp_to_limits(desired, kMin, kMax);
  EXPECT_TRUE(JointMapping::clutch_saturated_joints(
      desired, clamped, leader_continuous, leader_cont_ref, follower_ref,
      kOrder));
  EXPECT_NEAR(clamped[3], kMax[3], 1e-12);

  // Reverse a little: leave the stop from the limit, not from accumulated error.
  const double reverse = 0.1;
  leader_now[3] += reverse;
  const auto after = map_frame(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref);
  EXPECT_NEAR(after[3], kMax[3] + kJ4NegSigns[3] * reverse, 1e-9);
  EXPECT_LT(after[3], kMax[3]);
  EXPECT_GT(after[3], kMax[3] - 0.2);
}

TEST(JointMapping, RelativeJ4NegSignMapsLeaderNegativeToFollowerPositive) {
  JointMapping::JointArray leader_prev{};
  JointMapping::JointArray leader_continuous{};
  JointMapping::JointArray leader_cont_ref{};
  const JointMapping::JointArray follower_ref{};
  JointMapping::JointArray leader_now{};
  leader_now[3] = -0.2;
  const auto mapped = map_frame(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref);
  EXPECT_NEAR(mapped[3], 0.2, 1e-12);
}

// J1 crosses +pi: reported angle jumps from +2.6 to -3.1 (a -2pi discontinuity)
// while the physical motion is small. The command must follow the physical
// motion, not spin the follower a full turn.
TEST(JointMapping, RelativeUnwrapHandlesPiCrossing) {
  JointMapping::JointArray leader_prev{};
  leader_prev[0] = 2.6;
  JointMapping::JointArray leader_continuous{};
  leader_continuous[0] = 2.6;
  JointMapping::JointArray leader_cont_ref{};
  leader_cont_ref[0] = 2.6;
  const JointMapping::JointArray follower_ref{};
  JointMapping::JointArray leader_now{};
  leader_now[0] = -3.1;  // physically +2.6+0.583, wrapped by -2pi
  const auto mapped = JointMapping::apply_relative_joint_mapping(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref,
      kOrder, kJ4NegSigns);
  // frame delta = -3.1 - 2.6 = -5.7 -> +0.583 after +2pi unwrap.
  EXPECT_NEAR(mapped[0], 0.5831853071795865, 1e-9);
  EXPECT_NEAR(leader_continuous[0], 2.6 + 0.5831853071795865, 1e-9);
}

// The unwrap is generic across all joints. J3 (idx 2) and J5 (idx 4) share the
// same +-3.0 rad range as J1 and can also cross +-pi if the barrier is
// overpowered; both must follow the physical motion, not spin.
TEST(JointMapping, RelativeUnwrapCoversJ3AndJ5) {
  JointMapping::JointArray leader_prev{};
  leader_prev[2] = 2.6;   // J3 near +pi
  leader_prev[4] = -2.6;  // J5 near -pi
  JointMapping::JointArray leader_continuous = leader_prev;
  JointMapping::JointArray leader_cont_ref = leader_prev;
  const JointMapping::JointArray follower_ref{};
  JointMapping::JointArray leader_now{};
  leader_now[2] = -3.1;  // J3 wrapped by -2pi -> physically +0.583
  leader_now[4] = 3.1;   // J5 wrapped by +2pi -> physically -0.583
  const auto mapped = JointMapping::apply_relative_joint_mapping(
      leader_now, leader_prev, leader_continuous, leader_cont_ref, follower_ref,
      kOrder, kJ4NegSigns);
  EXPECT_NEAR(mapped[2], 0.5831853071795865, 1e-9);
  EXPECT_NEAR(mapped[4], -0.5831853071795865, 1e-9);
  EXPECT_NEAR(leader_continuous[2], 2.6 + 0.5831853071795865, 1e-9);
  EXPECT_NEAR(leader_continuous[4], -2.6 - 0.5831853071795865, 1e-9);
}

// A legitimate slow swing across the full J1 range (|delta| > pi) must NOT be
// folded: it accumulates over many small frames, each well below pi.
TEST(JointMapping, RelativeKeepsLegitimateLargeSwing) {
  JointMapping::JointArray leader_prev{};
  leader_prev[0] = 2.0;
  JointMapping::JointArray leader_continuous{};
  leader_continuous[0] = 2.0;
  JointMapping::JointArray leader_cont_ref{};
  leader_cont_ref[0] = 2.0;
  const JointMapping::JointArray follower_ref{};
  auto step = [&](double q) {
    JointMapping::JointArray now{};
    now[0] = q;
    auto m = JointMapping::apply_relative_joint_mapping(
        now, leader_prev, leader_continuous, leader_cont_ref, follower_ref,
        kOrder, kJ4NegSigns);
    leader_prev[0] = q;
    return m[0];
  };
  EXPECT_NEAR(step(1.0), -1.0, 1e-9);
  EXPECT_NEAR(step(0.0), -2.0, 1e-9);
  EXPECT_NEAR(step(-1.0), -3.0, 1e-9);
  EXPECT_NEAR(step(-2.0), -4.0, 1e-9);
}

TEST(JointMapping, SoftCompressIsIdentityInsideAndAsymptotesToLimit) {
  JointMapping::JointArray raw{};
  raw[0] = 0.5;
  raw[3] = kMax[3] + 1.0;  // far past J4 max
  const double delta = 0.087;
  const auto soft = JointMapping::soft_compress(raw, kMin, kMax, delta);
  EXPECT_NEAR(soft[0], 0.5, 1e-12);
  EXPECT_LT(soft[3], kMax[3]);
  EXPECT_GT(soft[3], kMax[3] - delta);
  // Value and slope continuity at soft edge: r = a = Fmax - delta → q = a.
  raw[3] = kMax[3] - delta;
  const auto at_edge = JointMapping::soft_compress(raw, kMin, kMax, delta);
  EXPECT_NEAR(at_edge[3], kMax[3] - delta, 1e-12);
}

TEST(JointMapping, BoundedLeashDragsOffsetAndCapsAtOMax) {
  JointMapping::JointArray follower_ref{};
  JointMapping::JointArray leader_cont_ref{};
  JointMapping::JointArray o_cal{};
  JointMapping::JointArray raw{};
  // Drive J0 past Fmax + lambda.
  const double lambda = 0.05;
  raw[0] = kMax[0] + lambda + 0.2;
  EXPECT_TRUE(JointMapping::apply_bounded_leash(
      raw, follower_ref, leader_cont_ref, kOrder, kJ4NegSigns, kMin, kMax, o_cal,
      lambda, 0.30));
  EXPECT_NEAR(raw[0], kMax[0] + lambda, 1e-9);
  EXPECT_NEAR(follower_ref[0], -0.2, 1e-9);

  // Further excess that would push |o| beyond o_max freezes o growth.
  raw[0] = kMax[0] + lambda + 0.5;
  const double o_before = follower_ref[0];
  EXPECT_TRUE(JointMapping::apply_bounded_leash(
      raw, follower_ref, leader_cont_ref, kOrder, kJ4NegSigns, kMin, kMax, o_cal,
      lambda, 0.25));
  EXPECT_NEAR(follower_ref[0], o_before, 1e-12);
  EXPECT_NEAR(raw[0], kMax[0] + lambda, 1e-9);
}

TEST(JointMapping, OffsetResyncMovesTowardOCalWithoutWorseningLimitMargin) {
  JointMapping::JointArray follower_ref{};
  follower_ref[0] = 0.20;
  JointMapping::JointArray leader_cont_ref{};
  JointMapping::JointArray o_cal{};  // zero
  JointMapping::JointArray q_target{};
  q_target[0] = 0.0;
  JointMapping::JointArray rate{};
  rate[0] = 0.05;
  const double soft_delta = 0.087;
  EXPECT_TRUE(JointMapping::apply_offset_resync(
      follower_ref, leader_cont_ref, kOrder, kJ4NegSigns, o_cal, q_target, kMin,
      kMax, rate, soft_delta));
  EXPECT_NEAR(follower_ref[0], 0.15, 1e-12);

  // Inside soft zone near upper limit: a positive step increases compression →
  // rejected.
  follower_ref[0] = 0.0;
  o_cal[0] = 0.5;
  q_target[0] = kMax[0] - soft_delta + 0.01;
  rate[0] = 0.05;
  EXPECT_FALSE(JointMapping::apply_offset_resync(
      follower_ref, leader_cont_ref, kOrder, kJ4NegSigns, o_cal, q_target, kMin,
      kMax, rate, soft_delta));
  EXPECT_NEAR(follower_ref[0], 0.0, 1e-12);
}
