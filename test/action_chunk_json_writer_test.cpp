#include "dr02_pro_inference/action_chunk_json_writer.hpp"

#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

int main() {
  using namespace dr02_pro_inference;
  try {
    const std::string path = "action_chunk_json_writer_test.json";
    ActionChunkJsonWriter writer;
    if (!writer.Open(path)) throw std::runtime_error(writer.LastError());
    Observation observation;
    observation.sequence = 7;
    observation.prompt = "press the \"switch\"\nnow";
    for (std::size_t index = 0; index < kPolicyDof; ++index) {
      observation.state[index] = static_cast<float>(index) / 100.0F;
    }
    const std::size_t image_size =
        kImageChannels * kImageHeight * kImageWidth;
    observation.cam_high.assign(image_size, 10);
    observation.cam_left_wrist.assign(image_size, 20);
    observation.cam_right_wrist.assign(image_size, 30);
    if (!writer.RecordInput(observation, 111111111, 111222222) ||
        !writer.MarkSubmitted(observation.sequence, 112222222)) {
      throw std::runtime_error(writer.LastError());
    }
    Observation rolling_observation = observation;
    rolling_observation.sequence = 8;
    rolling_observation.prompt = "rolling observation";
    if (!writer.RecordInput(rolling_observation, 211111111, 211222222) ||
        !writer.MarkSubmitted(rolling_observation.sequence, 212222222)) {
      throw std::runtime_error(writer.LastError());
    }
    ActionChunk chunk;
    chunk.sequence = 7;
    chunk.round_trip_ms = 92.5;
    chunk.actions.resize(2);
    for (std::size_t row = 0; row < chunk.actions.size(); ++row) {
      for (std::size_t column = 0; column < kPolicyDof; ++column) {
        chunk.actions[row][column] =
            static_cast<float>(row * kPolicyDof + column) / 10.0F;
      }
    }
    if (!writer.Append(chunk, 125.25, 123456789, true, 0, 0, 0)) {
      throw std::runtime_error(writer.LastError());
    }
    ActionChunk rolling_chunk = chunk;
    rolling_chunk.sequence = 8;
    if (!writer.Append(rolling_chunk, 225.25, 223456789, false, 12, 30, 10)) {
      throw std::runtime_error(writer.LastError());
    }

    std::ifstream input(path);
    const std::string json{std::istreambuf_iterator<char>(input),
                           std::istreambuf_iterator<char>()};
    if (json.find("\"format_version\": 6") == std::string::npos ||
        json.find("\"sequence\": 7") == std::string::npos ||
        json.find("\"sequence\": 8") == std::string::npos ||
        json.find("\"horizon\": 2") == std::string::npos ||
        json.find("\"right_arm_6\", \"left_gripper\", \"right_gripper\"") == std::string::npos ||
        json.find("\"warmup\": true") == std::string::npos ||
        json.find("\"first_executed_step\": 0") == std::string::npos ||
        json.find("\"executed_steps\": 0") == std::string::npos ||
        json.find("\"first_executed_step\": 12") == std::string::npos ||
        json.find("\"executed_steps\": 30") == std::string::npos ||
        json.find("\"blended_steps\": 10") == std::string::npos ||
        json.find("press the \\\"switch\\\"\\nnow") == std::string::npos ||
        json.find("\"state_sample_time_ns\": 111222222") ==
            std::string::npos ||
        json.find("\"submitted_time_ns\": 112222222") == std::string::npos ||
        json.find("3.0999999") == std::string::npos) {
      throw std::runtime_error("JSON content is incomplete");
    }
    std::cout << path << std::endl;
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
