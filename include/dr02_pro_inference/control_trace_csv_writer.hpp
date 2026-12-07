#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>
#include <utility>

#include "dr02_pro_inference/types.hpp"

namespace dr02_pro_inference {

struct ControlTraceSample {
  std::int64_t time_ns{0};
  std::uint64_t sequence{0};
  std::int64_t action_index{-1};
  std::size_t executed_steps{0};
  std::int64_t blend_step{-1};
  std::array<double, kArmDof> policy_left_arm{};
  std::array<double, kArmDof> command_left_arm{};
  std::array<double, kArmDof> feedback_left_arm{};
  std::array<double, kArmDof> policy_right_arm{};
  std::array<double, kArmDof> command_right_arm{};
  std::array<double, kArmDof> feedback_right_arm{};
  double policy_left_gripper{0.0};
  double command_left_gripper{0.0};
  double feedback_left_gripper{0.0};
  double policy_right_gripper{0.0};
  double command_right_gripper{0.0};
  double feedback_right_gripper{0.0};
  bool gripper_feedback_valid{false};
};

class ControlTraceCsvWriter {
 public:
  bool OpenForChunkJson(const std::string& chunk_json_path) {
    file_.close();
    file_.clear();
    last_error_.clear();
    const std::filesystem::path chunk_path(chunk_json_path);
    const std::filesystem::path parent = chunk_path.parent_path();
    output_path_ = parent / (chunk_path.stem().string() + "_control.csv");
    std::error_code error;
    if (!parent.empty()) {
      std::filesystem::create_directories(parent, error);
      if (error) {
        return Fail("cannot create control trace directory: " +
                    error.message());
      }
    }
    file_.open(output_path_, std::ios::out | std::ios::trunc);
    if (!file_) return Fail("cannot open " + output_path_.string());
    file_ << "time_ns,sequence,action_index,executed_steps,blend_step";
    WriteArmHeader("policy_left_arm");
    WriteArmHeader("command_left_arm");
    WriteArmHeader("feedback_left_arm");
    WriteArmHeader("policy_right_arm");
    WriteArmHeader("command_right_arm");
    WriteArmHeader("feedback_right_arm");
    file_ << ",policy_left_gripper,command_left_gripper,"
             "feedback_left_gripper,policy_right_gripper,"
             "command_right_gripper,feedback_right_gripper,"
             "gripper_feedback_valid\n";
    file_.flush();
    return static_cast<bool>(file_);
  }

  bool Append(const ControlTraceSample& sample) {
    if (!file_.is_open()) return Fail("control trace CSV is not open");
    file_ << sample.time_ns << ',' << sample.sequence << ','
          << sample.action_index << ',' << sample.executed_steps << ','
          << sample.blend_step << std::setprecision(17);
    WriteArm(sample.policy_left_arm);
    WriteArm(sample.command_left_arm);
    WriteArm(sample.feedback_left_arm);
    WriteArm(sample.policy_right_arm);
    WriteArm(sample.command_right_arm);
    WriteArm(sample.feedback_right_arm);
    file_ << ',' << sample.policy_left_gripper << ','
          << sample.command_left_gripper << ','
          << sample.feedback_left_gripper << ','
          << sample.policy_right_gripper << ','
          << sample.command_right_gripper << ','
          << sample.feedback_right_gripper << ','
          << (sample.gripper_feedback_valid ? 1 : 0) << '\n';
    file_.flush();
    if (!file_) return Fail("cannot append to " + output_path_.string());
    return true;
  }

  const std::filesystem::path& Path() const { return output_path_; }
  const std::string& LastError() const { return last_error_; }

 private:
  void WriteArmHeader(const char* prefix) {
    for (std::size_t index = 0; index < kArmDof; ++index) {
      file_ << ',' << prefix << '_' << index;
    }
  }

  void WriteArm(const std::array<double, kArmDof>& values) {
    for (const double value : values) file_ << ',' << value;
  }

  bool Fail(std::string error) {
    last_error_ = std::move(error);
    return false;
  }

  std::ofstream file_;
  std::filesystem::path output_path_;
  std::string last_error_;
};

}  // namespace dr02_pro_inference
