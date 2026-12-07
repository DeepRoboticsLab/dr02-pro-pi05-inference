#include "dr02_pro_inference/robot_controller.hpp"

#include <drdds/msg/joints.hpp>
#include <drdds/msg/joints_cmd.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "dr02_pro_inference/action_chunk_json_writer.hpp"
#include "dr02_pro_inference/bimanual_mapping.hpp"
#include "dr02_pro_inference/camera_manager.hpp"
#include "dr02_pro_inference/control_trace_csv_writer.hpp"
#include "dr02_pro_inference/policy_worker.hpp"
#include "dr02_pro_inference/types.hpp"

namespace dr02_pro_inference {
namespace {

using GripperMessage = std_msgs::msg::Int32MultiArray;

constexpr double kTransitionSeconds = 3.0;
constexpr double kPolicyPeriodSeconds = 1.0 / 30.0;
constexpr double kMaxArmStepPerFeedback = 0.006;
constexpr double kMaxGripperStepPerPolicyTick = 50.0;
constexpr double kMaxActionObservationAgeMs = 1000.0;
constexpr std::size_t kExpectedActionHorizon = 50;
constexpr std::size_t kExecutedActionsPerChunk = 10;
constexpr std::size_t kWarmupInferenceCount = 5;
static_assert(kExecutedActionsPerChunk <= kExpectedActionHorizon);
constexpr double kFeedbackTimeoutMs = 100.0;
constexpr double kMaxMotorTemperatureC = 110.0;
constexpr std::uint16_t kMotorControlWord = 4;

enum class Mode { Emergency, ZeroPos, Inference, Down };
enum class InferencePhase {
  ReadyToRequest,
  AwaitingChunk,
  ExecutingChunk
};

const char* ModeName(Mode mode) {
  switch (mode) {
    case Mode::Emergency:
      return "EmergencyHold";
    case Mode::ZeroPos:
      return "ZeroPos";
    case Mode::Inference:
      return "Inference";
    case Mode::Down:
      return "Down";
  }
  return "Unknown";
}

const char* InferencePhaseName(InferencePhase phase) {
  switch (phase) {
    case InferencePhase::ReadyToRequest:
      return "ready-to-request";
    case InferencePhase::AwaitingChunk:
      return "waiting";
    case InferencePhase::ExecutingChunk:
      return "executing-chunk";
  }
  return "unknown";
}

double Seconds(Clock::duration duration) {
  return std::chrono::duration<double>(duration).count();
}

double Milliseconds(Clock::duration duration) {
  return std::chrono::duration<double, std::milli>(duration).count();
}

double Clamp01(double value) { return std::clamp(value, 0.0, 1.0); }

double SmoothStep(double value) {
  const double t = Clamp01(value);
  return t * t * (3.0 - 2.0 * t);
}

std::array<double, kRobotDof> PositionKp() {
  std::array<double, kRobotDof> gains{};
  const std::array<double, 3> waist{600.0, 2800.0, 2300.0};
  const std::array<double, 7> arm{600.0, 600.0, 600.0, 600.0,
                                  90.0, 90.0, 90.0};
  const std::array<double, 6> leg{1800.0, 600.0, 600.0,
                                  1800.0, 600.0, 90.0};
  std::copy(waist.begin(), waist.end(), gains.begin());
  std::copy(arm.begin(), arm.end(), gains.begin() + 3);
  std::copy(arm.begin(), arm.end(), gains.begin() + 10);
  std::copy(leg.begin(), leg.end(), gains.begin() + 17);
  std::copy(leg.begin(), leg.end(), gains.begin() + 23);
  return gains;
}

std::array<double, kRobotDof> PositionKd() {
  std::array<double, kRobotDof> gains{};
  const std::array<double, 3> waist{6.0, 15.0, 20.0};
  const std::array<double, 7> arm{6.0, 6.0, 6.0, 6.0, 2.0, 2.0, 2.0};
  const std::array<double, 6> leg{24.0, 6.0, 6.0, 24.0, 6.0, 2.0};
  std::copy(waist.begin(), waist.end(), gains.begin());
  std::copy(arm.begin(), arm.end(), gains.begin() + 3);
  std::copy(arm.begin(), arm.end(), gains.begin() + 10);
  std::copy(leg.begin(), leg.end(), gains.begin() + 17);
  std::copy(leg.begin(), leg.end(), gains.begin() + 23);
  return gains;
}

JointArray DownPose(const JointArray& entry) {
  constexpr double deg = 0.01745329251994329577;
  JointArray goal = entry;
  const std::array<double, 17> upper{
      0.0, 0.0, 0.0,
      0.0, 7.0 * deg, 0.0, 68.0 * deg, 0.0, 0.0, 0.0,
      0.0, -7.0 * deg, 0.0, 68.0 * deg, 0.0, 0.0, 0.0};
  std::copy(upper.begin(), upper.end(), goal.begin());
  return goal;
}

}  // namespace

class RobotController::Impl {
 public:
  Impl(RobotController& node, RuntimeOptions options)
      : node_(node),
        options_(std::move(options)),
        policy_(options_.server_host, options_.server_port),
        kp_(PositionKp()),
        kd_(PositionKd()) {
    joint_command_pub_ =
        node_.create_publisher<drdds::msg::JointsCmd>("/JOINTS_CMD", 10);
    hand_command_pub_ = node_.create_publisher<GripperMessage>(
        "/gripper/position_cmd", 10);
    const auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
    cam_high_pub_ = node_.create_publisher<sensor_msgs::msg::Image>(
        "/dr02_pro_inference/cam_high/image_raw", image_qos);
    cam_left_wrist_pub_ = node_.create_publisher<sensor_msgs::msg::Image>(
        "/dr02_pro_inference/cam_left_wrist/image_raw", image_qos);
    cam_right_wrist_pub_ = node_.create_publisher<sensor_msgs::msg::Image>(
        "/dr02_pro_inference/cam_right_wrist/image_raw", image_qos);
    joint_subscription_ = node_.create_subscription<drdds::msg::Joints>(
        "/JOINTS_DATA", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
        [this](const drdds::msg::Joints::SharedPtr message) {
          HandleJoints(message);
        });
    hand_subscription_ = node_.create_subscription<GripperMessage>(
        "/gripper/position", 10,
        [this](const GripperMessage::SharedPtr message) {
          HandleHands(message);
        });
    watchdog_timer_ = node_.create_wall_timer(
        std::chrono::milliseconds(20), [this] { Watchdog(); });
    diagnostics_timer_ = node_.create_wall_timer(
        std::chrono::seconds(1), [this] { Diagnostics(); });
    camera_preview_timer_ = node_.create_wall_timer(
        std::chrono::milliseconds(33), [this] { PublishCameraPreviews(); });
  }

  ~Impl() { StopRuntime(); }

  bool StartRuntime() {
    if (started_) return true;
    if (action_json_.Open(options_.chunk_json_path)) {
      RCLCPP_INFO(node_.get_logger(), "OpenPI action chunks will be saved to %s",
                  options_.chunk_json_path.c_str());
    } else {
      action_json_error_reported_ = true;
      RCLCPP_ERROR(node_.get_logger(), "cannot initialize action JSON: %s",
                   action_json_.LastError().c_str());
    }
    if (control_trace_.OpenForChunkJson(options_.chunk_json_path)) {
      RCLCPP_INFO(node_.get_logger(), "30 Hz control trace will be saved to %s",
                  control_trace_.Path().c_str());
    } else {
      control_trace_error_reported_ = true;
      RCLCPP_ERROR(node_.get_logger(), "cannot initialize control trace: %s",
                   control_trace_.LastError().c_str());
    }
    policy_.Start();
    const bool camera_started = cameras_.Start();
    started_ = true;
    std::cout
        << "\nDR02 Pro OpenPI synchronous bimanual inference client\n"
        << "  z: ZeroPos (3 s)\n"
        << "  s: start inference (only from completed ZeroPos)\n"
        << "  e: emergency pose hold\n"
        << "  d: Down (3 s, only from EmergencyHold)\n"
        << "  Ctrl+C: exit\n"
        << "  motion publishing: "
        << (options_.enable_motion ? "ENABLED" : "DISABLED (dry-run)")
        << "\n  OpenPI: ws://" << options_.server_host << ':'
        << options_.server_port << "\n"
        << std::endl;
    if (!camera_started) {
      std::cerr << "[startup] cameras are unavailable: "
                << cameras_.LastError()
                << "; the robot will remain in hold/dry-run until restarted"
                << std::endl;
    }
    return camera_started;
  }

  void StopRuntime() {
    if (!started_) return;
    if (mode_ == Mode::Inference) FinalizeActiveChunk();
    policy_.Stop();
    cameras_.Stop();
    started_ = false;
  }

  void PostKey(char key) {
    const char normalized = static_cast<char>(
        std::tolower(static_cast<unsigned char>(key)));
    requested_key_.store(normalized);
  }

 private:
  struct BufferedActionChunk {
    ActionChunk chunk;
    double observation_age_ms_at_receive{0.0};
    std::int64_t received_time_ns{0};
    std::size_t executed_steps{0};
  };

  void HandleJoints(const drdds::msg::Joints::SharedPtr& message) {
    if (message->data.size() < kRobotDof) {
      RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                            "/JOINTS_DATA has %zu entries; expected 31",
                            message->data.size());
      return;
    }

    JointArray position{};
    double maximum_temperature = -std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < kRobotDof; ++index) {
      position[index] = message->data[index].position;
      if (!std::isfinite(position[index]) ||
          !std::isfinite(static_cast<double>(message->data[index].velocity)) ||
          !std::isfinite(static_cast<double>(message->data[index].torque))) {
        RCLCPP_ERROR(node_.get_logger(),
                     "non-finite joint feedback; command is suppressed");
        return;
      }
      maximum_temperature = std::max(
          maximum_temperature,
          static_cast<double>(message->data[index].motion_temp));
    }

    const auto now = Clock::now();
    feedback_position_ = position;
    last_feedback_at_ = now;
    if (!have_feedback_) {
      have_feedback_ = true;
      command_target_ = position;
      desired_target_ = position;
      mode_entry_position_ = position;
      mode_entered_at_ = now;
      RCLCPP_INFO(node_.get_logger(),
                  "first /JOINTS_DATA received; EmergencyHold active");
    }
    if (maximum_temperature > kMaxMotorTemperatureC &&
        mode_ != Mode::Emergency) {
      RCLCPP_ERROR(node_.get_logger(),
                   "motor temperature %.1f C exceeds %.1f C; entering hold",
                   maximum_temperature, kMaxMotorTemperatureC);
      EnterMode(Mode::Emergency, now);
    }

    ProcessKey(now);
    UpdateMode(now);
    PublishJointCommand(command_target_);
  }

  void HandleHands(const GripperMessage::SharedPtr& message) {
    if (message->data.size() != 2) return;
    const int side = message->data[0];
    if (side != 0 && side != 1) return;
    hand_position_[side] = message->data[1];
    have_hand_feedback_[side] = true;
  }

  void ProcessKey(Clock::time_point now) {
    const char key = requested_key_.exchange(0);
    if (key == 0) return;
    if (key == 'e') {
      EnterMode(Mode::Emergency, now);
      return;
    }
    if (key == 'z' &&
        (mode_ == Mode::Emergency || mode_ == Mode::Down)) {
      EnterMode(Mode::ZeroPos, now);
      return;
    }
    if (key == 's' && mode_ == Mode::ZeroPos) {
      if (Seconds(now - mode_entered_at_) >= kTransitionSeconds) {
        EnterMode(Mode::Inference, now);
      } else {
        inference_requested_ = true;
        RCLCPP_INFO(node_.get_logger(),
                    "Inference queued until ZeroPos completes");
      }
      return;
    }
    if (key == 'd' && mode_ == Mode::Emergency) {
      EnterMode(Mode::Down, now);
      return;
    }
    RCLCPP_WARN(node_.get_logger(), "key '%c' ignored in %s", key,
                ModeName(mode_));
  }

  void EnterMode(Mode next, Clock::time_point now) {
    if (mode_ == Mode::Inference && next != Mode::Inference) {
      FinalizeActiveChunk();
    }
    mode_ = next;
    mode_entered_at_ = now;
    mode_entry_position_ = feedback_position_;
    command_target_ = feedback_position_;
    desired_target_ = feedback_position_;
    inference_requested_ = false;
    active_chunk_.reset();
    action_index_ = 0;
    request_in_flight_ = false;
    inference_phase_ = InferencePhase::ReadyToRequest;
    last_policy_tick_ = Clock::time_point{};
    request_submitted_at_ = Clock::time_point{};
    hold_started_at_ = now;
    last_observation_captured_at_ = Clock::time_point{};
    if (next == Mode::Down) down_goal_ = DownPose(feedback_position_);
    if (next == Mode::Inference) {
      warmup_inferences_completed_ = 0;
      last_hand_command_[0] = CurrentHandPosition(0);
      last_hand_command_[1] = CurrentHandPosition(1);
      gripper_policy_target_ = last_hand_command_;
      RCLCPP_INFO(node_.get_logger(),
                  "Inference policy controls both arms and both grippers; "
                  "synchronous mode executes actions[0..%zu] only",
                  kExecutedActionsPerChunk - 1);
    }
    RCLCPP_INFO(node_.get_logger(), "state -> %s", ModeName(mode_));
  }

  void UpdateMode(Clock::time_point now) {
    switch (mode_) {
      case Mode::Emergency:
        command_target_ = mode_entry_position_;
        break;
      case Mode::ZeroPos:
        UpdateZero(now);
        break;
      case Mode::Inference:
        UpdateInference(now);
        break;
      case Mode::Down:
        UpdateDown(now);
        break;
    }
  }

  void UpdateZero(Clock::time_point now) {
    const double alpha = SmoothStep(
        Seconds(now - mode_entered_at_) / kTransitionSeconds);
    for (std::size_t index = 0; index < kRobotDof; ++index) {
      command_target_[index] = mode_entry_position_[index] * (1.0 - alpha);
    }
    if (inference_requested_ &&
        Seconds(now - mode_entered_at_) >= kTransitionSeconds) {
      EnterMode(Mode::Inference, now);
    }
  }

  void UpdateDown(Clock::time_point now) {
    const double alpha = SmoothStep(
        Seconds(now - mode_entered_at_) / kTransitionSeconds);
    for (std::size_t index = 0; index < kRobotDof; ++index) {
      command_target_[index] = mode_entry_position_[index] * (1.0 - alpha) +
                               down_goal_[index] * alpha;
    }
  }

  void UpdateInference(Clock::time_point now) {
    AcceptLatestAction(now);
    bool policy_tick = false;
    std::int64_t applied_action_index = -1;
    bool chunk_completed = false;
    if (last_policy_tick_ == Clock::time_point{} ||
        Seconds(now - last_policy_tick_) >= kPolicyPeriodSeconds) {
      policy_tick = true;
      last_policy_tick_ = now;
      if (!active_chunk_) {
        SubmitObservation(now);
      } else if (action_index_ < kExecutedActionsPerChunk) {
        applied_action_index = static_cast<std::int64_t>(action_index_);
        ApplyPolicyAction(active_chunk_->chunk.actions[action_index_++]);
        ++active_chunk_->executed_steps;
        chunk_completed = action_index_ == kExecutedActionsPerChunk;
      }
    }

    // Move both arm commands toward the latest policy target at the same per-
    // feedback bound used by the data-collection controller. Other joints stay
    // at the inference-entry pose.
    for (std::size_t index = kLeftRobotArmStart;
         index < kRightRobotArmStart + kArmDof; ++index) {
      const double delta = std::clamp(
          desired_target_[index] - command_target_[index],
          -kMaxArmStepPerFeedback, kMaxArmStepPerFeedback);
      command_target_[index] += delta;
    }

    if (policy_tick && active_chunk_) {
      RecordControlTrace(applied_action_index);
    }
    if (chunk_completed) {
      const auto sequence = active_chunk_->chunk.sequence;
      FinalizeActiveChunk();
      inference_phase_ = InferencePhase::ReadyToRequest;
      hold_started_at_ = now;
      RCLCPP_INFO(node_.get_logger(),
                  "completed chunk sequence=%llu actions[0..%zu]; holding "
                  "while waiting for a new stationary observation",
                  static_cast<unsigned long long>(sequence),
                  kExecutedActionsPerChunk - 1);
    }

    if (request_in_flight_ &&
        Milliseconds(now - request_submitted_at_) >
            options_.action_timeout_ms) {
      RCLCPP_ERROR(node_.get_logger(),
                   "OpenPI inference timed out after %.0f ms; entering hold",
                   Milliseconds(now - request_submitted_at_));
      EnterMode(Mode::Emergency, now);
    }
  }

  void SubmitObservation(Clock::time_point now) {
    if (active_chunk_ || request_in_flight_ || policy_.Busy()) return;
    CameraSnapshot snapshot;
    if (!cameras_.GetLatest(snapshot)) return;
    if (snapshot.captured_at < hold_started_at_) return;
    if (last_observation_captured_at_ != Clock::time_point{} &&
        snapshot.captured_at <= last_observation_captured_at_) {
      return;
    }

    Observation observation;
    observation.sequence = ++observation_sequence_;
    observation.captured_at = snapshot.captured_at;
    observation.prompt = options_.prompt;
    observation.cam_high = std::move(snapshot.cam_high);
    observation.cam_left_wrist = std::move(snapshot.cam_left_wrist);
    observation.cam_right_wrist = std::move(snapshot.cam_right_wrist);
    observation.state = MakeBimanualPolicyState(
        feedback_position_,
        std::array<double, 2>{CurrentHandPosition(0),
                              CurrentHandPosition(1)});
    if (!action_json_error_reported_) {
      const auto ros_now_ns = node_.now().nanoseconds();
      const auto camera_age_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              now - observation.captured_at)
              .count();
      const auto camera_capture_time_ns = ros_now_ns - camera_age_ns;
      if (!action_json_.RecordInput(observation, camera_capture_time_ns,
                                    ros_now_ns)) {
        action_json_error_reported_ = true;
        RCLCPP_ERROR(node_.get_logger(), "cannot save model input: %s",
                     action_json_.LastError().c_str());
      }
    }
    pending_observation_sequence_ = observation.sequence;
    last_observation_captured_at_ = observation.captured_at;
    if (!action_json_error_reported_ &&
        !action_json_.MarkSubmitted(observation.sequence,
                                    node_.now().nanoseconds())) {
      action_json_error_reported_ = true;
      RCLCPP_ERROR(node_.get_logger(), "cannot timestamp model input: %s",
                   action_json_.LastError().c_str());
    }
    policy_.Submit(std::move(observation));
    request_in_flight_ = true;
    inference_phase_ = InferencePhase::AwaitingChunk;
    request_submitted_at_ = now;
    RCLCPP_INFO(node_.get_logger(),
                "submitted stationary observation sequence=%llu; holding "
                "until its chunk arrives",
                static_cast<unsigned long long>(
                    pending_observation_sequence_));
  }

  void AcceptLatestAction(Clock::time_point now) {
    ActionChunk chunk;
    if (!policy_.TryTakeLatest(chunk)) return;
    const double observation_age_ms =
        Milliseconds(now - chunk.observation_captured_at);
    if (!request_in_flight_ ||
        chunk.sequence != pending_observation_sequence_) {
      RCLCPP_WARN(node_.get_logger(),
                  "discarded unexpected OpenPI chunk: sequence=%llu "
                  "expected=%llu phase=%s",
                  static_cast<unsigned long long>(chunk.sequence),
                  static_cast<unsigned long long>(pending_observation_sequence_),
                  InferencePhaseName(inference_phase_));
      return;
    }
    request_in_flight_ = false;
    if (chunk.actions.size() != kExpectedActionHorizon ||
        observation_age_ms > kMaxActionObservationAgeMs) {
      RCLCPP_WARN(node_.get_logger(),
                  "discarded OpenPI chunk: horizon=%zu (expected %zu) "
                  "observation_age=%.1f ms",
                  chunk.actions.size(), kExpectedActionHorizon,
                  observation_age_ms);
      if (!active_chunk_) inference_phase_ = InferencePhase::ReadyToRequest;
      return;
    }
    const bool warmup =
        warmup_inferences_completed_ < kWarmupInferenceCount;
    const std::int64_t received_time_ns = node_.now().nanoseconds();
    last_round_trip_ms_ = chunk.round_trip_ms;
    last_observation_age_ms_ = observation_age_ms;
    if (warmup) {
      AppendChunkLog(chunk, observation_age_ms, received_time_ns, true, 0, 0,
                     0);
      ++warmup_inferences_completed_;
      // Require a camera frame newer than the completed warmup inference before
      // submitting the next stationary warmup observation.
      hold_started_at_ = now;
      inference_phase_ = InferencePhase::ReadyToRequest;
      RCLCPP_INFO(node_.get_logger(),
                  "accepted warmup OpenPI chunk %zu/%zu; not executing",
                  warmup_inferences_completed_, kWarmupInferenceCount);
      return;
    }
    BufferedActionChunk buffered;
    buffered.chunk = std::move(chunk);
    buffered.observation_age_ms_at_receive = observation_age_ms;
    buffered.received_time_ns = received_time_ns;
    ActivateChunk(std::move(buffered));
    RCLCPP_INFO(node_.get_logger(),
                "accepted OpenPI chunk sequence=%llu; executing actions[0..%zu]",
                static_cast<unsigned long long>(active_chunk_->chunk.sequence),
                kExecutedActionsPerChunk - 1);
  }

  void ActivateChunk(BufferedActionChunk chunk) {
    chunk.executed_steps = 0;
    action_index_ = 0;
    active_chunk_ = std::move(chunk);
    inference_phase_ = InferencePhase::ExecutingChunk;
  }

  void AppendChunkLog(const ActionChunk& chunk, double observation_age_ms,
                      std::int64_t received_time_ns, bool warmup,
                      std::size_t first_executed_step,
                      std::size_t executed_steps,
                      std::size_t blended_steps) {
    if (action_json_error_reported_) return;
    if (!action_json_.Append(chunk, observation_age_ms, received_time_ns,
                             warmup, first_executed_step, executed_steps,
                             blended_steps)) {
      action_json_error_reported_ = true;
      RCLCPP_ERROR(node_.get_logger(), "cannot save action JSON: %s",
                   action_json_.LastError().c_str());
    }
  }

  void FinalizeActiveChunk() {
    if (!active_chunk_) return;
    AppendChunkLog(active_chunk_->chunk,
                   active_chunk_->observation_age_ms_at_receive,
                   active_chunk_->received_time_ns, false, 0,
                   active_chunk_->executed_steps, 0);
    active_chunk_.reset();
  }

  void RecordControlTrace(std::int64_t applied_action_index) {
    if (control_trace_error_reported_ || !active_chunk_) return;
    ControlTraceSample sample;
    sample.time_ns = node_.now().nanoseconds();
    sample.sequence = active_chunk_->chunk.sequence;
    sample.action_index = applied_action_index;
    sample.executed_steps = active_chunk_->executed_steps;
    sample.blend_step = -1;
    for (std::size_t index = 0; index < kArmDof; ++index) {
      sample.policy_left_arm[index] =
          desired_target_[kLeftRobotArmStart + index];
      sample.command_left_arm[index] =
          command_target_[kLeftRobotArmStart + index];
      sample.feedback_left_arm[index] =
          feedback_position_[kLeftRobotArmStart + index];
      sample.policy_right_arm[index] =
          desired_target_[kRightRobotArmStart + index];
      sample.command_right_arm[index] =
          command_target_[kRightRobotArmStart + index];
      sample.feedback_right_arm[index] =
          feedback_position_[kRightRobotArmStart + index];
    }
    sample.policy_left_gripper = gripper_policy_target_[0];
    sample.command_left_gripper = last_hand_command_[0];
    sample.feedback_left_gripper = CurrentHandPosition(0);
    sample.policy_right_gripper = gripper_policy_target_[1];
    sample.command_right_gripper = last_hand_command_[1];
    sample.feedback_right_gripper = CurrentHandPosition(1);
    sample.gripper_feedback_valid =
        have_hand_feedback_[0] && have_hand_feedback_[1];
    if (!control_trace_.Append(sample)) {
      control_trace_error_reported_ = true;
      RCLCPP_ERROR(node_.get_logger(), "cannot save control trace: %s",
                   control_trace_.LastError().c_str());
    }
  }

  void ApplyPolicyAction(const PolicyAction& action) {
    SetBimanualPolicyTargets(action, desired_target_, gripper_policy_target_);
    StepBimanualGripperCommands(gripper_policy_target_,
                                kMaxGripperStepPerPolicyTick,
                                last_hand_command_);
    PublishHandCommand(last_hand_command_);
  }

  double CurrentHandPosition(std::size_t index) const {
    return have_hand_feedback_[index] ? hand_position_[index]
                                      : last_hand_command_[index];
  }

  void PublishJointCommand(const JointArray& position) {
    if (!options_.enable_motion) return;
    drdds::msg::JointsCmd message;
    FillHeader(message, joint_frame_id_++);
    message.data.resize(kRobotDof);
    for (std::size_t index = 0; index < kRobotDof; ++index) {
      auto& joint = message.data[index];
      joint.data_id = static_cast<std::uint16_t>(index);
      joint.control_word = kMotorControlWord;
      joint.position = static_cast<float>(position[index]);
      joint.velocity = 0.0F;
      joint.torque = 0.0F;
      joint.kp = static_cast<float>(kp_[index]);
      joint.kd = static_cast<float>(kd_[index]);
    }
    joint_command_pub_->publish(message);
  }

  void PublishHandCommand(const std::array<double, 2>& position) {
    if (!options_.enable_motion) return;
    const auto encode_position = [](double value) {
      return static_cast<std::int32_t>(std::lround(std::clamp(value, 0.0, 1000.0)));
    };
    GripperMessage message;
    message.data = {2, encode_position(position[0]), encode_position(position[1])};
    hand_command_pub_->publish(message);
  }

  void FillHeader(drdds::msg::JointsCmd& message, std::uint64_t frame_id) {
    const auto stamp = node_.now();
    const std::int64_t nanoseconds = stamp.nanoseconds();
    message.header.frame_id = frame_id;
    message.header.stamp.sec =
        static_cast<std::int32_t>(nanoseconds / 1000000000LL);
    message.header.stamp.nanosec =
        static_cast<std::uint32_t>(nanoseconds % 1000000000LL);
  }

  void PublishCameraPreviews() {
    if (cam_high_pub_->get_subscription_count() == 0 &&
        cam_left_wrist_pub_->get_subscription_count() == 0 &&
        cam_right_wrist_pub_->get_subscription_count() == 0) {
      return;
    }
    CameraSnapshot snapshot;
    if (!cameras_.GetLatest(snapshot)) return;
    PublishCameraPreview(cam_high_pub_, snapshot.cam_high, "cam_high");
    PublishCameraPreview(cam_left_wrist_pub_, snapshot.cam_left_wrist,
                         "cam_left_wrist");
    PublishCameraPreview(cam_right_wrist_pub_, snapshot.cam_right_wrist,
                         "cam_right_wrist");
  }

  void PublishCameraPreview(
      const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& publisher,
      const ChwImage& chw, const char* frame_id) {
    if (publisher->get_subscription_count() == 0) return;
    constexpr std::size_t plane = kImageHeight * kImageWidth;
    if (chw.size() != plane * kImageChannels) return;

    sensor_msgs::msg::Image message;
    message.header.stamp = node_.now();
    message.header.frame_id = frame_id;
    message.height = kImageHeight;
    message.width = kImageWidth;
    message.encoding = "rgb8";
    message.is_bigendian = false;
    message.step = kImageWidth * kImageChannels;
    message.data.resize(chw.size());
    for (std::size_t pixel = 0; pixel < plane; ++pixel) {
      for (std::size_t channel = 0; channel < kImageChannels; ++channel) {
        message.data[pixel * kImageChannels + channel] =
            chw[channel * plane + pixel];
      }
    }
    publisher->publish(std::move(message));
  }

  void Watchdog() {
    if (!have_feedback_) return;
    const double age_ms = Milliseconds(Clock::now() - last_feedback_at_);
    if (age_ms > kFeedbackTimeoutMs && mode_ != Mode::Emergency) {
      RCLCPP_ERROR(node_.get_logger(),
                   "joint feedback timeout %.1f ms; entering hold", age_ms);
      EnterMode(Mode::Emergency, Clock::now());
    }
  }

  void Diagnostics() {
    const std::string policy_error = policy_.LastError();
    const std::size_t action_size =
        active_chunk_ ? active_chunk_->chunk.actions.size() : 0;
    const std::size_t executed_steps =
        active_chunk_ ? active_chunk_->executed_steps : 0;
    RCLCPP_INFO(node_.get_logger(),
                "mode=%s cycle=%s feedback=%s cameras=%s warmup=%zu/%zu "
                "action=%zu/%zu executed=%zu/%zu request=%s "
                "rtt=%.1fms obs_age=%.1fms%s%s",
                ModeName(mode_), InferencePhaseName(inference_phase_),
                have_feedback_ ? "yes" : "no",
                cameras_.Ready() ? "ready" : "not-ready",
                warmup_inferences_completed_, kWarmupInferenceCount,
                action_index_, action_size, executed_steps,
                kExecutedActionsPerChunk,
                request_in_flight_ ? "in-flight" : "idle",
                last_round_trip_ms_, last_observation_age_ms_,
                policy_error.empty() ? "" :
                " policy_error=", policy_error.empty() ? "" :
                policy_error.c_str());
  }

  RobotController& node_;
  RuntimeOptions options_;
  CameraManager cameras_;
  PolicyWorker policy_;
  ActionChunkJsonWriter action_json_;
  ControlTraceCsvWriter control_trace_;
  rclcpp::Publisher<drdds::msg::JointsCmd>::SharedPtr joint_command_pub_;
  rclcpp::Publisher<GripperMessage>::SharedPtr hand_command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr cam_high_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr cam_left_wrist_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr cam_right_wrist_pub_;
  rclcpp::Subscription<drdds::msg::Joints>::SharedPtr joint_subscription_;
  rclcpp::Subscription<GripperMessage>::SharedPtr hand_subscription_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr camera_preview_timer_;

  const std::array<double, kRobotDof> kp_;
  const std::array<double, kRobotDof> kd_;
  JointArray feedback_position_{};
  JointArray command_target_{};
  JointArray desired_target_{};
  JointArray mode_entry_position_{};
  JointArray down_goal_{};
  std::array<double, 2> hand_position_{1000.0, 1000.0};
  std::array<double, 2> last_hand_command_{1000.0, 1000.0};
  std::array<double, 2> gripper_policy_target_{1000.0, 1000.0};
  std::optional<BufferedActionChunk> active_chunk_;
  std::size_t action_index_{0};
  std::size_t warmup_inferences_completed_{0};
  std::uint64_t observation_sequence_{0};
  std::uint64_t pending_observation_sequence_{0};
  std::uint64_t joint_frame_id_{0};
  Clock::time_point last_feedback_at_{};
  Clock::time_point mode_entered_at_{};
  Clock::time_point last_policy_tick_{};
  Clock::time_point request_submitted_at_{};
  Clock::time_point hold_started_at_{};
  Clock::time_point last_observation_captured_at_{};
  Mode mode_{Mode::Emergency};
  InferencePhase inference_phase_{InferencePhase::ReadyToRequest};
  std::atomic<char> requested_key_{0};
  double last_round_trip_ms_{0.0};
  double last_observation_age_ms_{0.0};
  bool started_{false};
  bool have_feedback_{false};
  std::array<bool, 2> have_hand_feedback_{};
  bool inference_requested_{false};
  bool request_in_flight_{false};
  bool action_json_error_reported_{false};
  bool control_trace_error_reported_{false};
};

RobotController::RobotController(RuntimeOptions options)
    : rclcpp::Node("dr02_pro_inference"),
      impl_(std::make_unique<Impl>(*this, std::move(options))) {}

RobotController::~RobotController() = default;
bool RobotController::StartRuntime() { return impl_->StartRuntime(); }
void RobotController::StopRuntime() { impl_->StopRuntime(); }
void RobotController::PostKey(char key) { impl_->PostKey(key); }

}  // namespace dr02_pro_inference
