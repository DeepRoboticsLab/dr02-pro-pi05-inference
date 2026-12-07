#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "dr02_pro_inference/openpi_protocol.hpp"

using namespace dr02_pro_inference;

namespace {

void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void CheckActionRoundTrip(bool float64) {
  std::vector<PolicyAction> expected(50);
  for (std::size_t row = 0; row < expected.size(); ++row) {
    for (std::size_t column = 0; column < kPolicyDof; ++column) {
      expected[row][column] =
          static_cast<float>(row * kPolicyDof + column) / 100.0F;
    }
  }
  const auto payload =
      test_support::EncodeSyntheticActionResponse(expected, float64);
  ValidateMessagePack(payload);
  const auto actual = DecodeActions(payload);
  Check(actual.size() == expected.size(), "action horizon mismatch");
  for (std::size_t row = 0; row < expected.size(); ++row) {
    for (std::size_t column = 0; column < kPolicyDof; ++column) {
      Check(std::abs(actual[row][column] - expected[row][column]) < 1e-6F,
            "action value mismatch");
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  Observation observation;
  observation.prompt = "press the switch";
  observation.cam_high.resize(kImageChannels * kImageHeight * kImageWidth, 1);
  observation.cam_left_wrist.resize(
      kImageChannels * kImageHeight * kImageWidth, 2);
  observation.cam_right_wrist.resize(
      kImageChannels * kImageHeight * kImageWidth, 3);
  for (std::size_t i = 0; i < observation.state.size(); ++i) {
    observation.state[i] = static_cast<float>(i) / 10.0F;
  }
  const auto request = EncodeObservation(observation);
  ValidateMessagePack(request);
  constexpr std::size_t image_bytes = 3 * 3 * 480 * 640;
  Check(request.size() > image_bytes, "observation payload is unexpectedly small");
  Check(request.size() < image_bytes + 4096, "observation payload is unexpectedly large");
  if (argc == 2) {
    std::ofstream output(argv[1], std::ios::binary | std::ios::trunc);
    output.write(reinterpret_cast<const char*>(request.data()),
                 static_cast<std::streamsize>(request.size()));
    Check(output.good(), "failed to write observation payload");
  }

  CheckActionRoundTrip(false);
  CheckActionRoundTrip(true);
  std::cout << "protocol_test passed; observation_bytes=" << request.size()
            << std::endl;
  return 0;
}
