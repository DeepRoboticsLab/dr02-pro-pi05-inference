#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "dr02_pro_inference/types.hpp"

namespace dr02_pro_inference {

class ProtocolError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Encodes exactly the msgpack-numpy observation consumed by the pinned OpenPI
// WebsocketPolicyServer. Runtime code does not require Python or msgpack-c.
std::vector<std::uint8_t> EncodeObservation(const Observation& observation);

// Decodes response["actions"] from OpenPI. Float32 and float64 ndarrays are
// accepted; all other response fields are skipped.
std::vector<PolicyAction> DecodeActions(
    const std::vector<std::uint8_t>& payload);

// Used for the initial server metadata frame and tests.
void ValidateMessagePack(const std::vector<std::uint8_t>& payload);

namespace test_support {
std::vector<std::uint8_t> EncodeSyntheticActionResponse(
    const std::vector<PolicyAction>& actions, bool float64);
}  // namespace test_support

}  // namespace dr02_pro_inference
