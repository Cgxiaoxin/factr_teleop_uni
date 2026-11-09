#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "L1Robot.h"
#include "teleop_mapping/joint_mapping.hpp"

namespace skye_robot_driver {

// SDK core only. ROS node lives in driver_node. Degrees stay inside this class.
class DriverCore : public teleop_mapping::JointMapping {
 public:
  enum class Arm { kLeft, kRight };

  struct TerminalPacket {
    FXChnType chn{FX_CHN_CANFD};
    std::vector<std::uint8_t> data;
    unsigned int receiving_time_ms{0};
  };

  // Aligned with FXStateType for 0..3; PD kept as optional escape hatch.
  enum class ControlMode {
    kIdle = 0,
    kPosition = 1,
    kImpJoint = 2,
    kImpCart = 3,
    kPd = 11,
  };

  using JointArray = std::array<double, 7>;
  // SDK flange array order is interpreted as Fx, Fy, Fz, Tx, Ty, Tz.
  using WrenchArray = std::array<double, 6>;

  struct DualArmState {
    JointArray left_position{};
    JointArray right_position{};
    JointArray left_velocity{};
    JointArray right_velocity{};
    JointArray left_sensor_torque{};
    JointArray right_sensor_torque{};
    JointArray left_external_torque{};
    JointArray right_external_torque{};
    WrenchArray left_flange_wrench{};
    WrenchArray right_flange_wrench{};
  };

  struct ImpedanceGains {
    JointArray k{{2.0, 2.0, 2.0, 2.0, 2.0, 1.0, 1.0}};
    JointArray d{{0.4, 0.4, 0.4, 0.4, 0.4, 0.4, 0.4}};
  };

  struct ConnectConfig {
    ControlMode mode{ControlMode::kImpJoint};
    int left_vel_ratio{10};
    int left_acc_ratio{10};
    int right_vel_ratio{10};
    int right_acc_ratio{10};
    int cmd_cycle_time_ms{4};
    ImpedanceGains joint_gains{};
    ImpedanceGains cart_gains{};
  };

  DriverCore() = default;
  DriverCore(const DriverCore &) = delete;
  DriverCore &operator=(const DriverCore &) = delete;

  static FXObjType sdk_object_for_arm(Arm arm);
  static const char *mode_name(ControlMode mode);
  static std::optional<ControlMode> mode_from_int(int value);
  static JointArray ros_radians_to_sdk_degrees(const JointArray &radians);
  static JointArray sdk_degrees_to_ros_radians(const JointArray &degrees);

  bool connect_and_enable(
      const std::array<unsigned char, 4> &ip, const ConnectConfig &config);
  // Link only (no control mode). Use before RS485 gripper init if runtime
  // thread would contend with terminal I/O.
  bool link_controller(const std::array<unsigned char, 4> &ip);
  // Apply cycle time + enter control mode after optional gripper setup.
  bool configure_and_enable(const ConnectConfig &config);
  // PD cycle time only; safe to call before RS485 gripper init.
  bool apply_comm_config(int cmd_cycle_time_ms);
  bool switch_control_mode(ControlMode mode);
  bool set_speed_rates(int left_vel, int left_acc, int right_vel, int right_acc);
  bool command_allowed() const;
  ControlMode control_mode() const;
  FXStateType current_state(Arm arm) const;
  bool hold_current();
  bool hold_current(Arm arm);
  bool stop_motion();
  bool emergency_stop();
  bool send_position(Arm arm, const JointArray &target_rad);
  std::optional<DualArmState> read_state() const;
  // Decode without hardware I/O; only positions and velocities change units.
  static DualArmState decode_state(const ROBOT_RT &feedback);
  std::optional<int> get_cmd_cycle_time_ms() const;
  bool linked() const;
  const std::string &last_error() const;

  // End-effector terminal passthrough (CANFD / 485). Requires linked_.
  bool terminal_clear(FXTerminalType terminal);
  bool terminal_set(
      FXTerminalType terminal, FXChnType chn,
      const std::uint8_t *data, std::size_t len,
      unsigned int timeout_ms = 100);
  std::optional<TerminalPacket> terminal_get(
      FXTerminalType terminal, unsigned int timeout_ms = 100);

  void shutdown();

 private:
  static constexpr unsigned int kThreadId = 1;
  static constexpr unsigned int kModeTimeoutMs = 10000;

  bool reset_errors_unlocked();
  bool enter_mode_unlocked(ControlMode mode);
  bool send_position_unlocked(Arm arm, const JointArray &target_rad);
  bool hold_current_arm_unlocked(Arm arm);

  // Runtime path: joint feedback/commands, link, mode, shutdown (GetRT / SetJointPos).
  mutable std::mutex runtime_mutex_;
  // Terminal path: CANFD / RS485 passthrough (gripper). Split so long Modbus/CAN
  // ACK waits do not starve joint_states at 250 Hz. SDK assumed thread-safe
  // across these two API families (Orin Robotiq + Thor DM4310).
  mutable std::mutex terminal_mutex_;
  std::atomic<bool> linked_{false};
  bool control_ready_{false};
  ControlMode mode_{ControlMode::kImpJoint};
  ConnectConfig config_{};
  std::string last_error_;
};

}  // namespace skye_robot_driver
