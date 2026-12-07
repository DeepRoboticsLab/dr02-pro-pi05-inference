#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>

#include "dr02_pro_inference/types.hpp"

namespace dr02_pro_inference {

class ActionChunkJsonWriter {
 public:
  bool Open(const std::string& path) {
    file_.close();
    file_.clear();
    last_error_.clear();
    pending_inputs_.clear();
    has_chunks_ = false;

    output_path_ = std::filesystem::path(path);
    const auto parent = output_path_.parent_path();
    image_directory_ =
        parent / (output_path_.stem().string() + "_images");
    std::error_code error;
    if (!parent.empty()) {
      std::filesystem::create_directories(parent, error);
      if (error) return Fail("cannot create output directory: " + error.message());
    }
    std::filesystem::create_directories(image_directory_, error);
    if (error) return Fail("cannot create image directory: " + error.message());

    file_.open(output_path_, std::ios::out | std::ios::trunc);
    if (!file_) return Fail("cannot open " + path);
    file_ << "{\n"
          << "  \"format_version\": 6,\n"
          << "  \"timestamp_unit\": \"nanoseconds\",\n"
          << "  \"state_layout\": [" << LayoutJson() << "],\n"
          << "  \"action_layout\": [" << LayoutJson() << "],\n"
          << "  \"chunks\": [";
    tail_ = file_.tellp();
    file_ << "\n  ]\n}\n";
    file_.flush();
    if (!file_) return Fail("cannot initialize " + path);
    return true;
  }

  bool RecordInput(const Observation& observation,
                   std::int64_t camera_capture_time_ns,
                   std::int64_t state_sample_time_ns) {
    if (!file_.is_open()) return Fail("action JSON is not open");
    PolicyInput input;
    input.sequence = observation.sequence;
    input.camera_capture_time_ns = camera_capture_time_ns;
    input.state_sample_time_ns = state_sample_time_ns;
    input.state = observation.state;
    input.prompt = observation.prompt;
    if (!SaveImage(observation.sequence, "cam_high", observation.cam_high,
                   input.cam_high_path) ||
        !SaveImage(observation.sequence, "cam_left_wrist",
                   observation.cam_left_wrist, input.cam_left_wrist_path) ||
        !SaveImage(observation.sequence, "cam_right_wrist",
                   observation.cam_right_wrist, input.cam_right_wrist_path)) {
      return false;
    }
    pending_inputs_[observation.sequence] = std::move(input);
    return true;
  }

  bool MarkSubmitted(std::uint64_t sequence, std::int64_t submitted_time_ns) {
    const auto found = pending_inputs_.find(sequence);
    if (found == pending_inputs_.end()) {
      return Fail("cannot timestamp missing input sequence " +
                  std::to_string(sequence));
    }
    found->second.submitted_time_ns = submitted_time_ns;
    return true;
  }

  bool Append(const ActionChunk& chunk, double observation_age_ms,
              std::int64_t received_time_ns, bool warmup,
              std::size_t first_executed_step,
              std::size_t executed_steps,
              std::size_t blended_steps) {
    if (!file_.is_open()) return Fail("action JSON is not open");
    const auto found = pending_inputs_.find(chunk.sequence);
    if (found == pending_inputs_.end()) {
      return Fail("model input is missing for output sequence " +
                  std::to_string(chunk.sequence));
    }
    const PolicyInput& input = found->second;

    file_.seekp(tail_);
    if (has_chunks_) file_ << ',';
    file_ << "\n    {\n"
          << "      \"sequence\": " << chunk.sequence << ",\n"
          << "      \"input\": {\n"
          << "        \"camera_capture_time_ns\": "
          << input.camera_capture_time_ns << ",\n"
          << "        \"state_sample_time_ns\": "
          << input.state_sample_time_ns << ",\n"
          << "        \"submitted_time_ns\": "
          << input.submitted_time_ns << ",\n"
          << "        \"prompt\": \"" << EscapeJson(input.prompt)
          << "\",\n"
          << "        \"state\": [";
    WritePolicyVector(input.state);
    file_ << "],\n"
          << "        \"images\": {\n";
    WriteImageJson("cam_high", input.cam_high_path, false);
    WriteImageJson("cam_left_wrist", input.cam_left_wrist_path, false);
    WriteImageJson("cam_right_wrist", input.cam_right_wrist_path, true);
    file_ << "        }\n"
          << "      },\n"
          << "      \"output\": {\n"
          << "        \"received_time_ns\": " << received_time_ns << ",\n"
          << std::setprecision(10)
          << "        \"round_trip_ms\": " << chunk.round_trip_ms << ",\n"
          << "        \"observation_age_ms\": " << observation_age_ms
          << ",\n"
          << "        \"warmup\": " << (warmup ? "true" : "false")
          << ",\n"
          << "        \"first_executed_step\": " << first_executed_step
          << ",\n"
          << "        \"executed_steps\": " << executed_steps << ",\n"
          << "        \"blended_steps\": " << blended_steps << ",\n"
          << "        \"horizon\": " << chunk.actions.size() << ",\n"
          << "        \"actions\": [";
    for (std::size_t row = 0; row < chunk.actions.size(); ++row) {
      file_ << (row == 0 ? "\n" : ",\n") << "          [";
      WritePolicyVector(chunk.actions[row]);
      file_ << ']';
    }
    file_ << "\n        ]\n"
          << "      }\n"
          << "    }";
    tail_ = file_.tellp();
    file_ << "\n  ]\n}\n";
    file_.flush();
    if (!file_) return Fail("cannot append to " + output_path_.string());
    has_chunks_ = true;
    pending_inputs_.erase(found);
    return true;
  }

  const std::string& LastError() const { return last_error_; }

 private:
  struct PolicyInput {
    std::uint64_t sequence{0};
    std::int64_t camera_capture_time_ns{0};
    std::int64_t state_sample_time_ns{0};
    std::int64_t submitted_time_ns{0};
    PolicyState state{};
    std::string prompt;
    std::string cam_high_path;
    std::string cam_left_wrist_path;
    std::string cam_right_wrist_path;
  };

  static const char* LayoutJson() {
    return "\"left_arm_0\", \"left_arm_1\", \"left_arm_2\", "
           "\"left_arm_3\", \"left_arm_4\", \"left_arm_5\", "
           "\"left_arm_6\", "
           "\"right_arm_0\", \"right_arm_1\", \"right_arm_2\", "
           "\"right_arm_3\", \"right_arm_4\", \"right_arm_5\", "
           "\"right_arm_6\", \"left_gripper\", \"right_gripper\"";
  }

  static std::string EscapeJson(const std::string& value) {
    std::ostringstream escaped;
    for (const unsigned char character : value) {
      switch (character) {
        case '"':
          escaped << "\\\"";
          break;
        case '\\':
          escaped << "\\\\";
          break;
        case '\n':
          escaped << "\\n";
          break;
        case '\r':
          escaped << "\\r";
          break;
        case '\t':
          escaped << "\\t";
          break;
        default:
          if (character < 0x20) {
            escaped << "\\u" << std::hex << std::setw(4)
                    << std::setfill('0') << static_cast<int>(character)
                    << std::dec;
          } else {
            escaped << static_cast<char>(character);
          }
      }
    }
    return escaped.str();
  }

  bool SaveImage(std::uint64_t sequence, const char* camera,
                 const ChwImage& chw, std::string& relative_path) {
    constexpr std::size_t plane = kImageHeight * kImageWidth;
    if (chw.size() != plane * kImageChannels) {
      return Fail(std::string(camera) + " has an invalid image size");
    }
    std::ostringstream filename;
    filename << "sequence_" << std::setw(6) << std::setfill('0') << sequence
             << '_' << camera << ".ppm";
    const auto path = image_directory_ / filename.str();
    std::ofstream image(path, std::ios::binary | std::ios::trunc);
    if (!image) return Fail("cannot open " + path.string());
    image << "P6\n" << kImageWidth << ' ' << kImageHeight << "\n255\n";
    ChwImage rgb(chw.size());
    for (std::size_t pixel = 0; pixel < plane; ++pixel) {
      for (std::size_t channel = 0; channel < kImageChannels; ++channel) {
        rgb[pixel * kImageChannels + channel] =
            chw[channel * plane + pixel];
      }
    }
    image.write(reinterpret_cast<const char*>(rgb.data()),
                static_cast<std::streamsize>(rgb.size()));
    image.close();
    if (!image) return Fail("cannot write " + path.string());
    relative_path =
        (image_directory_.filename() / filename.str()).generic_string();
    return true;
  }

  void WritePolicyVector(const PolicyState& values) {
    for (std::size_t index = 0; index < values.size(); ++index) {
      if (index != 0) file_ << ", ";
      file_ << std::setprecision(std::numeric_limits<float>::max_digits10)
            << values[index];
    }
  }

  void WriteImageJson(const char* name, const std::string& path, bool last) {
    file_ << "          \"" << name << "\": {\"path\": \""
          << EscapeJson(path)
          << "\", \"shape\": [3, " << kImageHeight << ", " << kImageWidth
          << "], \"dtype\": \"uint8\", \"format\": \"P6_PPM\"}"
          << (last ? "\n" : ",\n");
  }

  bool Fail(std::string error) {
    last_error_ = std::move(error);
    return false;
  }

  std::ofstream file_;
  std::streampos tail_{};
  std::filesystem::path output_path_;
  std::filesystem::path image_directory_;
  std::map<std::uint64_t, PolicyInput> pending_inputs_;
  std::string last_error_;
  bool has_chunks_{false};
};

}  // namespace dr02_pro_inference
