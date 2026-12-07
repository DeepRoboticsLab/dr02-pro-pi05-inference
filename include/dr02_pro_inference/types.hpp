#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace dr02_pro_inference {

constexpr std::size_t kRobotDof = 31;
constexpr std::size_t kPolicyDof = 16;
constexpr std::size_t kArmDof = 7;
constexpr int kImageHeight = 480;
constexpr int kImageWidth = 640;
constexpr int kImageChannels = 3;

using Clock = std::chrono::steady_clock;
using JointArray = std::array<double, kRobotDof>;
using PolicyState = std::array<float, kPolicyDof>;
using PolicyAction = std::array<float, kPolicyDof>;
using ChwImage = std::vector<std::uint8_t>;

struct Observation {
  std::uint64_t sequence{0};
  Clock::time_point captured_at{};
  PolicyState state{};
  ChwImage cam_high;
  ChwImage cam_left_wrist;
  ChwImage cam_right_wrist;
  std::string prompt;
};

struct ActionChunk {
  std::uint64_t sequence{0};
  Clock::time_point observation_captured_at{};
  double round_trip_ms{0.0};
  std::vector<PolicyAction> actions;
};

}  // namespace dr02_pro_inference
