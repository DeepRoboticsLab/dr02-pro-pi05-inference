#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace dr02_pro_inference {

struct RuntimeOptions {
  std::string server_host{"127.0.0.1"};
  std::uint16_t server_port{8000};
  std::string prompt{"press the switch"};
  std::string chunk_json_path{"log/openpi_action_chunks.json"};
  int action_timeout_ms{1500};
  bool enable_motion{false};
};

class RobotController : public rclcpp::Node {
 public:
  explicit RobotController(RuntimeOptions options);
  ~RobotController() override;

  bool StartRuntime();
  void StopRuntime();
  void PostKey(char key);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace dr02_pro_inference
