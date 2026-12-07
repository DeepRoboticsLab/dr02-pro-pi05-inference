#pragma once

#include <algorithm>
#include <array>
#include <cstddef>

#include "dr02_pro_inference/types.hpp"

namespace dr02_pro_inference {

inline constexpr std::size_t kLeftRobotArmStart = 3;
inline constexpr std::size_t kRightRobotArmStart = 10;
inline constexpr std::size_t kLeftPolicyArmStart = 0;
inline constexpr std::size_t kRightPolicyArmStart = 7;
inline constexpr std::size_t kLeftPolicyGripper = 14;
inline constexpr std::size_t kRightPolicyGripper = 15;

static_assert(kLeftRobotArmStart + kArmDof == kRightRobotArmStart);
static_assert(kRightRobotArmStart + kArmDof == 17);
static_assert(kLeftPolicyArmStart + kArmDof == kRightPolicyArmStart);
static_assert(kRightPolicyArmStart + kArmDof == kLeftPolicyGripper);

inline const std::array<double, 14>& ArmLowerLimits() {
  static const std::array<double, 14> values{
      -1.2, -0.7, -1.6, -0.2, -2.6, -1.45, -1.45,
      -1.2, -1.8, -1.6, -0.2, -2.6, -1.45, -1.45};
  return values;
}

inline const std::array<double, 14>& ArmUpperLimits() {
  static const std::array<double, 14> values{
      1.4, 1.8, 1.6, 1.8, 2.6, 1.45, 1.45,
      1.4, 0.7, 1.6, 1.8, 2.6, 1.45, 1.45};
  return values;
}

inline double ClampUnit(double value) {
  return std::clamp(value, 0.0, 1.0);
}

inline PolicyState MakeBimanualPolicyState(
    const JointArray& feedback_position,
    const std::array<double, 2>& hand_position) {
  PolicyState state{};
  for (std::size_t index = 0; index < kArmDof; ++index) {
    state[kLeftPolicyArmStart + index] =
        static_cast<float>(feedback_position[kLeftRobotArmStart + index]);
    state[kRightPolicyArmStart + index] =
        static_cast<float>(feedback_position[kRightRobotArmStart + index]);
  }
  state[kLeftPolicyGripper] =
      static_cast<float>(1.0 - ClampUnit(hand_position[0] / 1000.0));
  state[kRightPolicyGripper] =
      static_cast<float>(1.0 - ClampUnit(hand_position[1] / 1000.0));
  return state;
}

inline void SetBimanualPolicyTargets(
    const PolicyAction& action, JointArray& desired_target,
    std::array<double, 2>& gripper_policy_target) {
  const auto& lower = ArmLowerLimits();
  const auto& upper = ArmUpperLimits();
  for (std::size_t index = 0; index < kArmDof; ++index) {
    desired_target[kLeftRobotArmStart + index] = std::clamp(
        static_cast<double>(action[kLeftPolicyArmStart + index]),
        lower[index], upper[index]);
    desired_target[kRightRobotArmStart + index] = std::clamp(
        static_cast<double>(action[kRightPolicyArmStart + index]),
        lower[kArmDof + index], upper[kArmDof + index]);
  }
  gripper_policy_target[0] =
      1000.0 * (1.0 - ClampUnit(action[kLeftPolicyGripper]));
  gripper_policy_target[1] =
      1000.0 * (1.0 - ClampUnit(action[kRightPolicyGripper]));
}

inline void StepBimanualGripperCommands(
    const std::array<double, 2>& gripper_policy_target, double max_step,
    std::array<double, 2>& last_hand_command) {
  for (std::size_t side = 0; side < last_hand_command.size(); ++side) {
    const double delta = std::clamp(
        gripper_policy_target[side] - last_hand_command[side], -max_step,
        max_step);
    last_hand_command[side] += delta;
  }
}

}  // namespace dr02_pro_inference
