#include "dr02_pro_inference/control_trace_csv_writer.hpp"

#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

int main() {
  using namespace dr02_pro_inference;
  try {
    ControlTraceCsvWriter writer;
    if (!writer.OpenForChunkJson("trace_test/openpi_action_chunks.json")) {
      throw std::runtime_error(writer.LastError());
    }
    ControlTraceSample sample;
    sample.time_ns = 123456789;
    sample.sequence = 8;
    sample.action_index = 4;
    sample.executed_steps = 1;
    sample.blend_step = 0;
    sample.policy_left_arm.fill(-0.1);
    sample.command_left_arm.fill(-0.2);
    sample.feedback_left_arm.fill(-0.3);
    sample.policy_right_arm.fill(0.1);
    sample.command_right_arm.fill(0.2);
    sample.feedback_right_arm.fill(0.3);
    sample.policy_left_gripper = 100.0;
    sample.command_left_gripper = 50.0;
    sample.feedback_left_gripper = 25.0;
    sample.policy_right_gripper = 900.0;
    sample.command_right_gripper = 950.0;
    sample.feedback_right_gripper = 975.0;
    sample.gripper_feedback_valid = true;
    if (!writer.Append(sample)) throw std::runtime_error(writer.LastError());

    std::ifstream input(writer.Path());
    const std::string csv{std::istreambuf_iterator<char>(input),
                          std::istreambuf_iterator<char>()};
    if (csv.find("policy_left_arm_0") == std::string::npos ||
        csv.find("feedback_left_gripper") == std::string::npos ||
        csv.find("policy_right_arm_0") == std::string::npos ||
        csv.find("feedback_right_gripper") == std::string::npos ||
        csv.find("123456789,8,4,1,0") == std::string::npos ||
        csv.find(",100,50,25,900,950,975,1") == std::string::npos) {
      throw std::runtime_error("control trace CSV content is incomplete");
    }
    std::cout << writer.Path() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
