#include "dr02_pro_inference/bimanual_mapping.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void ExpectNear(double actual, double expected) {
  if (std::abs(actual - expected) > 1e-6) {
    throw std::runtime_error("bimanual mapping value mismatch");
  }
}

}  // namespace

int main() {
  using namespace dr02_pro_inference;
  try {
    JointArray feedback{};
    for (std::size_t index = 0; index < kArmDof; ++index) {
      feedback[kLeftRobotArmStart + index] = 0.1 * (index + 1);
      feedback[kRightRobotArmStart + index] = -0.1 * (index + 1);
    }
    const PolicyState state =
        MakeBimanualPolicyState(feedback, std::array<double, 2>{0.0, 1000.0});
    for (std::size_t index = 0; index < kArmDof; ++index) {
      ExpectNear(state[index], 0.1 * (index + 1));
      ExpectNear(state[7 + index], -0.1 * (index + 1));
    }
    ExpectNear(state[14], 1.0);
    ExpectNear(state[15], 0.0);

    PolicyAction action{};
    action[0] = -2.0F;
    action[8] = 2.0F;
    action[14] = 0.0F;
    action[15] = 1.0F;
    JointArray desired{};
    std::array<double, 2> gripper_target{};
    SetBimanualPolicyTargets(action, desired, gripper_target);
    ExpectNear(desired[kLeftRobotArmStart], ArmLowerLimits()[0]);
    ExpectNear(desired[kRightRobotArmStart + 1], ArmUpperLimits()[8]);
    ExpectNear(gripper_target[0], 1000.0);
    ExpectNear(gripper_target[1], 0.0);

    std::array<double, 2> command{500.0, 500.0};
    StepBimanualGripperCommands(gripper_target, 50.0, command);
    ExpectNear(command[0], 550.0);
    ExpectNear(command[1], 450.0);
    std::cout << "bimanual policy mapping passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
