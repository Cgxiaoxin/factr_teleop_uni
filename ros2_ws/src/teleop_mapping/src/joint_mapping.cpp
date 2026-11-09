#include "teleop_mapping/joint_mapping.hpp"
#include <algorithm>
#include <cmath>

namespace teleop_mapping {
bool JointMapping::validate_target(
    const JointArray &target, const JointArray &minimum,
    const JointArray &maximum) {
  return !first_invalid_joint(target, minimum, maximum).has_value();
}

std::optional<std::size_t> JointMapping::first_invalid_joint(
    const JointArray &target, const JointArray &minimum,
    const JointArray &maximum) {
  for (std::size_t i = 0; i < target.size(); ++i) {
    if (!std::isfinite(target[i]) || target[i] < minimum[i] ||
        target[i] > maximum[i]) {
      return i;
    }
  }
  return std::nullopt;
}

std::optional<std::size_t> JointMapping::first_non_finite(
    const JointArray &target) {
  for (std::size_t i = 0; i < target.size(); ++i) {
    if (!std::isfinite(target[i])) {
      return i;
    }
  }
  return std::nullopt;
}

JointMapping::JointArray JointMapping::clamp_to_limits(
    const JointArray &target, const JointArray &minimum,
    const JointArray &maximum) {
  JointArray clamped{};
  for (std::size_t i = 0; i < target.size(); ++i) {
    if (!std::isfinite(target[i])) {
      clamped[i] = target[i];
      continue;
    }
    clamped[i] = std::clamp(target[i], minimum[i], maximum[i]);
  }
  return clamped;
}

JointMapping::JointArray JointMapping::apply_joint_mapping(
    const JointArray &leader, const std::array<int, 7> &joint_order,
    const JointArray &signs, const JointArray &offsets) {
  JointArray mapped{};
  for (std::size_t out = 0; out < mapped.size(); ++out) {
    const int src = joint_order[out];
    mapped[out] =
        leader[static_cast<std::size_t>(src)] * signs[out] + offsets[out];
  }
  return mapped;
}

JointMapping::JointArray JointMapping::apply_relative_joint_mapping(
    const JointArray &leader_now, const JointArray &leader_prev,
    JointArray &leader_continuous, const JointArray &leader_cont_ref,
    const JointArray &follower_ref, const std::array<int, 7> &joint_order,
    const JointArray &signs) {
  constexpr double kPi = 3.14159265358979323846;
  JointArray mapped{};
  for (std::size_t out = 0; out < mapped.size(); ++out) {
    const int src = joint_order[out];
    const std::size_t s = static_cast<std::size_t>(src);
    // Unwrap the frame-to-frame delta: at the control rate per-frame motion is
    // far below pi, so a jump beyond pi means the reported angle wrapped by
    // 2*pi (e.g. leader J1/J3 crossing +-pi). Correct it to keep tracking the
    // physical angle. Legitimate slow swings accumulate over many small frames.
    double frame_delta = leader_now[s] - leader_prev[s];
    if (frame_delta > kPi) {
      frame_delta -= 2.0 * kPi;
    } else if (frame_delta < -kPi) {
      frame_delta += 2.0 * kPi;
    }
    leader_continuous[s] += frame_delta;
    const double delta = leader_continuous[s] - leader_cont_ref[s];
    mapped[out] = follower_ref[out] + signs[out] * delta;
  }
  return mapped;
}

JointMapping::JointArray JointMapping::effective_offset(
    const JointArray &follower_ref, const JointArray &leader_cont_ref,
    const std::array<int, 7> &joint_order, const JointArray &signs) {
  JointArray o{};
  for (std::size_t out = 0; out < o.size(); ++out) {
    const auto src = static_cast<std::size_t>(joint_order[out]);
    o[out] = follower_ref[out] - signs[out] * leader_cont_ref[src];
  }
  return o;
}

JointMapping::JointArray JointMapping::soft_compress(
    const JointArray &raw, const JointArray &minimum,
    const JointArray &maximum, double delta) {
  JointArray out{};
  const double d = std::max(delta, 1e-9);
  for (std::size_t i = 0; i < raw.size(); ++i) {
    if (!std::isfinite(raw[i])) {
      out[i] = raw[i];
      continue;
    }
    const double hi = maximum[i];
    const double lo = minimum[i];
    const double a_hi = hi - d;
    const double a_lo = lo + d;
    if (raw[i] > a_hi) {
      out[i] = a_hi + d * std::tanh((raw[i] - a_hi) / d);
    } else if (raw[i] < a_lo) {
      out[i] = a_lo + d * std::tanh((raw[i] - a_lo) / d);
    } else {
      out[i] = raw[i];
    }
  }
  return out;
}

bool JointMapping::apply_bounded_leash(
    JointArray &raw_target, JointArray &follower_ref,
    const JointArray &leader_cont_ref, const std::array<int, 7> &joint_order,
    const JointArray &signs, const JointArray &minimum,
    const JointArray &maximum, const JointArray &o_cal, double lambda,
    double o_max) {
  bool touched = false;
  const double lam = std::max(0.0, lambda);
  const double o_cap = std::max(0.0, o_max);
  for (std::size_t out = 0; out < raw_target.size(); ++out) {
    if (!std::isfinite(raw_target[out])) {
      continue;
    }
    const auto src = static_cast<std::size_t>(joint_order[out]);
    const double o_eff =
        follower_ref[out] - signs[out] * leader_cont_ref[src];
    const double hi_leash = maximum[out] + lam;
    const double lo_leash = minimum[out] - lam;
    double excess = 0.0;
    if (raw_target[out] > hi_leash) {
      excess = raw_target[out] - hi_leash;
    } else if (raw_target[out] < lo_leash) {
      excess = raw_target[out] - lo_leash;
    } else {
      continue;
    }
    // Dragging o by -excess brings raw back to the leash end.
    const double o_new = o_eff - excess;
    if (std::abs(o_new - o_cal[out]) > o_cap &&
        std::abs(o_new - o_cal[out]) > std::abs(o_eff - o_cal[out])) {
      // Freeze further offset growth away from calibration; clamp command only.
      raw_target[out] = std::clamp(raw_target[out], lo_leash, hi_leash);
      touched = true;
      continue;
    }
    follower_ref[out] -= excess;
    raw_target[out] -= excess;
    touched = true;
    (void)src;
  }
  return touched;
}

bool JointMapping::apply_offset_resync(
    JointArray &follower_ref, const JointArray &leader_cont_ref,
    const std::array<int, 7> &joint_order, const JointArray &signs,
    const JointArray &o_cal, const JointArray &q_target,
    const JointArray &minimum, const JointArray &maximum,
    const JointArray &rate_limit, double soft_delta) {
  bool moved = false;
  const double d = std::max(soft_delta, 0.0);
  auto compression = [d](double q, double lo, double hi) {
    const double a_hi = hi - d;
    const double a_lo = lo + d;
    return std::max(0.0, std::max(q - a_hi, a_lo - q));
  };
  for (std::size_t out = 0; out < follower_ref.size(); ++out) {
    const auto src = static_cast<std::size_t>(joint_order[out]);
    const double o_eff =
        follower_ref[out] - signs[out] * leader_cont_ref[src];
    const double err = o_cal[out] - o_eff;
    if (err == 0.0 || !std::isfinite(err)) {
      continue;
    }
    const double lim = std::max(0.0, rate_limit[out]);
    if (lim <= 0.0) {
      continue;
    }
    const double step = std::clamp(err, -lim, lim);
    const double q_new = q_target[out] + step;
    if (compression(q_new, minimum[out], maximum[out]) >
        compression(q_target[out], minimum[out], maximum[out]) + 1e-12) {
      continue;
    }
    follower_ref[out] += step;
    moved = true;
    (void)src;
  }
  return moved;
}

bool JointMapping::clutch_saturated_joints(
    const JointArray &desired, const JointArray &clamped,
    const JointArray &leader_continuous, JointArray &leader_cont_ref,
    JointArray &follower_ref, const std::array<int, 7> &joint_order) {
  bool clutched = false;
  for (std::size_t out = 0; out < desired.size(); ++out) {
    if (desired[out] == clamped[out]) {
      continue;
    }
    const auto src = static_cast<std::size_t>(joint_order[out]);
    leader_cont_ref[src] = leader_continuous[src];
    follower_ref[out] = clamped[out];
    clutched = true;
  }
  return clutched;
}

bool JointMapping::delta_was_limited(
    const JointArray &desired, const JointArray &limited) {
  for (std::size_t i = 0; i < desired.size(); ++i) {
    if (desired[i] != limited[i]) {
      return true;
    }
  }
  return false;
}

JointMapping::JointArray JointMapping::limit_delta(
    const JointArray &desired, const JointArray &previous,
    double max_delta_per_cycle) {
  JointArray limited{};
  for (std::size_t i = 0; i < desired.size(); ++i) {
    const double delta = desired[i] - previous[i];
    if (delta > max_delta_per_cycle) {
      limited[i] = previous[i] + max_delta_per_cycle;
    } else if (delta < -max_delta_per_cycle) {
      limited[i] = previous[i] - max_delta_per_cycle;
    } else {
      limited[i] = desired[i];
    }
  }
  return limited;
}

}
