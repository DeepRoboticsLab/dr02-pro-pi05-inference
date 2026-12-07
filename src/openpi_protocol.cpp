#include "dr02_pro_inference/openpi_protocol.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <string_view>
#include <utility>

namespace dr02_pro_inference {
namespace {

class Writer {
 public:
  const std::vector<std::uint8_t>& data() const { return data_; }

  void Map(std::uint32_t size) {
    if (size <= 15) {
      Byte(static_cast<std::uint8_t>(0x80U | size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xde);
      U16(static_cast<std::uint16_t>(size));
    } else {
      Byte(0xdf);
      U32(size);
    }
  }

  void Array(std::uint32_t size) {
    if (size <= 15) {
      Byte(static_cast<std::uint8_t>(0x90U | size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xdc);
      U16(static_cast<std::uint16_t>(size));
    } else {
      Byte(0xdd);
      U32(size);
    }
  }

  void String(std::string_view value) {
    const auto size = static_cast<std::uint32_t>(value.size());
    if (size <= 31) {
      Byte(static_cast<std::uint8_t>(0xa0U | size));
    } else if (size <= std::numeric_limits<std::uint8_t>::max()) {
      Byte(0xd9);
      Byte(static_cast<std::uint8_t>(size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xda);
      U16(static_cast<std::uint16_t>(size));
    } else {
      Byte(0xdb);
      U32(size);
    }
    Bytes(value.data(), value.size());
  }

  void Binary(const void* value, std::size_t size) {
    if (size <= std::numeric_limits<std::uint8_t>::max()) {
      Byte(0xc4);
      Byte(static_cast<std::uint8_t>(size));
    } else if (size <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xc5);
      U16(static_cast<std::uint16_t>(size));
    } else if (size <= std::numeric_limits<std::uint32_t>::max()) {
      Byte(0xc6);
      U32(static_cast<std::uint32_t>(size));
    } else {
      throw ProtocolError("msgpack binary value is too large");
    }
    Bytes(value, size);
  }

  void BinaryKey(std::string_view key) { Binary(key.data(), key.size()); }

  void Boolean(bool value) { Byte(value ? 0xc3 : 0xc2); }

  void Unsigned(std::uint64_t value) {
    if (value <= 0x7f) {
      Byte(static_cast<std::uint8_t>(value));
    } else if (value <= std::numeric_limits<std::uint8_t>::max()) {
      Byte(0xcc);
      Byte(static_cast<std::uint8_t>(value));
    } else if (value <= std::numeric_limits<std::uint16_t>::max()) {
      Byte(0xcd);
      U16(static_cast<std::uint16_t>(value));
    } else if (value <= std::numeric_limits<std::uint32_t>::max()) {
      Byte(0xce);
      U32(static_cast<std::uint32_t>(value));
    } else {
      Byte(0xcf);
      U64(value);
    }
  }

  void Float64(double value) {
    Byte(0xcb);
    std::uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    U64(bits);
  }

  void NumpyUInt8(const ChwImage& image) {
    constexpr std::size_t expected =
        kImageChannels * kImageHeight * kImageWidth;
    if (image.size() != expected) {
      throw ProtocolError("image must have CHW shape (3, 480, 640)");
    }
    NumpyHeader("|u1", {kImageChannels, kImageHeight, kImageWidth},
                image.data(), image.size());
  }

  void NumpyFloat32(const float* values, std::size_t count,
                    const std::vector<std::size_t>& shape) {
    NumpyHeader("<f4", shape, values, count * sizeof(float));
  }

  void NumpyFloat64(const double* values, std::size_t count,
                    const std::vector<std::size_t>& shape) {
    NumpyHeader("<f8", shape, values, count * sizeof(double));
  }

 private:
  void NumpyHeader(std::string_view dtype,
                   const std::vector<std::size_t>& shape, const void* bytes,
                   std::size_t byte_count) {
    // msgpack_numpy.py uses byte-string keys for the ndarray envelope.
    Map(4);
    BinaryKey("__ndarray__");
    Boolean(true);
    BinaryKey("data");
    Binary(bytes, byte_count);
    BinaryKey("dtype");
    String(dtype);
    BinaryKey("shape");
    Array(static_cast<std::uint32_t>(shape.size()));
    for (const std::size_t dimension : shape) {
      Unsigned(dimension);
    }
  }

  void Byte(std::uint8_t value) { data_.push_back(value); }

  void Bytes(const void* value, std::size_t size) {
    const auto* first = static_cast<const std::uint8_t*>(value);
    data_.insert(data_.end(), first, first + size);
  }

  void U16(std::uint16_t value) {
    Byte(static_cast<std::uint8_t>((value >> 8U) & 0xffU));
    Byte(static_cast<std::uint8_t>(value & 0xffU));
  }

  void U32(std::uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8) {
      Byte(static_cast<std::uint8_t>((value >> shift) & 0xffU));
    }
  }

  void U64(std::uint64_t value) {
    for (int shift = 56; shift >= 0; shift -= 8) {
      Byte(static_cast<std::uint8_t>((value >> shift) & 0xffU));
    }
  }

  std::vector<std::uint8_t> data_;
};

class Reader {
 public:
  explicit Reader(const std::vector<std::uint8_t>& data) : data_(data) {}

  bool empty() const { return offset_ == data_.size(); }

  std::uint32_t MapSize() {
    const std::uint8_t code = Byte();
    if ((code & 0xf0U) == 0x80U) {
      return code & 0x0fU;
    }
    if (code == 0xde) {
      return U16();
    }
    if (code == 0xdf) {
      return U32();
    }
    throw ProtocolError("expected msgpack map");
  }

  std::uint32_t ArraySize() {
    const std::uint8_t code = Byte();
    if ((code & 0xf0U) == 0x90U) {
      return code & 0x0fU;
    }
    if (code == 0xdc) {
      return U16();
    }
    if (code == 0xdd) {
      return U32();
    }
    throw ProtocolError("expected msgpack array");
  }

  std::string TextOrBinary() {
    const std::uint8_t code = Byte();
    std::uint32_t size = 0;
    if ((code & 0xe0U) == 0xa0U) {
      size = code & 0x1fU;
    } else if (code == 0xd9 || code == 0xc4) {
      size = Byte();
    } else if (code == 0xda || code == 0xc5) {
      size = U16();
    } else if (code == 0xdb || code == 0xc6) {
      size = U32();
    } else {
      throw ProtocolError("expected msgpack string or binary value");
    }
    Need(size);
    std::string result(reinterpret_cast<const char*>(data_.data() + offset_),
                       size);
    offset_ += size;
    return result;
  }

  std::vector<std::uint8_t> Binary() {
    const std::uint8_t code = Byte();
    std::uint32_t size = 0;
    if (code == 0xc4) {
      size = Byte();
    } else if (code == 0xc5) {
      size = U16();
    } else if (code == 0xc6) {
      size = U32();
    } else {
      throw ProtocolError("expected msgpack binary value");
    }
    Need(size);
    std::vector<std::uint8_t> result(data_.begin() + offset_,
                                     data_.begin() + offset_ + size);
    offset_ += size;
    return result;
  }

  std::uint64_t Unsigned() {
    const std::uint8_t code = Byte();
    if (code <= 0x7f) {
      return code;
    }
    switch (code) {
      case 0xcc:
        return Byte();
      case 0xcd:
        return U16();
      case 0xce:
        return U32();
      case 0xcf:
        return U64();
      default:
        throw ProtocolError("expected non-negative msgpack integer");
    }
  }

  void Skip() {
    const std::uint8_t code = Peek();
    if (code <= 0x7f || code >= 0xe0 || code == 0xc0 || code == 0xc2 ||
        code == 0xc3) {
      ++offset_;
      return;
    }
    if ((code & 0xe0U) == 0xa0U) {
      ++offset_;
      SkipBytes(code & 0x1fU);
      return;
    }
    if ((code & 0xf0U) == 0x90U) {
      ++offset_;
      for (std::uint32_t i = 0; i < (code & 0x0fU); ++i) Skip();
      return;
    }
    if ((code & 0xf0U) == 0x80U) {
      ++offset_;
      for (std::uint32_t i = 0; i < (code & 0x0fU); ++i) {
        Skip();
        Skip();
      }
      return;
    }

    ++offset_;
    switch (code) {
      case 0xc4:
      case 0xd9:
        SkipBytes(Byte());
        return;
      case 0xc5:
      case 0xda:
        SkipBytes(U16());
        return;
      case 0xc6:
      case 0xdb:
        SkipBytes(U32());
        return;
      case 0xca:
      case 0xce:
      case 0xd2:
        SkipBytes(4);
        return;
      case 0xcb:
      case 0xcf:
      case 0xd3:
        SkipBytes(8);
        return;
      case 0xcc:
      case 0xd0:
        SkipBytes(1);
        return;
      case 0xcd:
      case 0xd1:
        SkipBytes(2);
        return;
      case 0xdc: {
        const std::uint32_t size = U16();
        for (std::uint32_t i = 0; i < size; ++i) Skip();
        return;
      }
      case 0xdd: {
        const std::uint32_t size = U32();
        for (std::uint32_t i = 0; i < size; ++i) Skip();
        return;
      }
      case 0xde: {
        const std::uint32_t size = U16();
        for (std::uint32_t i = 0; i < size; ++i) {
          Skip();
          Skip();
        }
        return;
      }
      case 0xdf: {
        const std::uint32_t size = U32();
        for (std::uint32_t i = 0; i < size; ++i) {
          Skip();
          Skip();
        }
        return;
      }
      default:
        throw ProtocolError("unsupported msgpack type while skipping");
    }
  }

 private:
  std::uint8_t Peek() {
    Need(1);
    return data_[offset_];
  }

  std::uint8_t Byte() {
    Need(1);
    return data_[offset_++];
  }

  std::uint16_t U16() {
    const std::uint16_t result =
        (static_cast<std::uint16_t>(Byte()) << 8U) | Byte();
    return result;
  }

  std::uint32_t U32() {
    std::uint32_t result = 0;
    for (int i = 0; i < 4; ++i) result = (result << 8U) | Byte();
    return result;
  }

  std::uint64_t U64() {
    std::uint64_t result = 0;
    for (int i = 0; i < 8; ++i) result = (result << 8U) | Byte();
    return result;
  }

  void Need(std::size_t count) const {
    if (count > data_.size() - offset_) {
      throw ProtocolError("truncated msgpack payload");
    }
  }

  void SkipBytes(std::size_t count) {
    Need(count);
    offset_ += count;
  }

  const std::vector<std::uint8_t>& data_;
  std::size_t offset_{0};
};

struct NumpyArray {
  std::string dtype;
  std::vector<std::size_t> shape;
  std::vector<std::uint8_t> bytes;
};

NumpyArray ReadNumpyArray(Reader& reader) {
  NumpyArray result;
  bool marker = false;
  const std::uint32_t fields = reader.MapSize();
  for (std::uint32_t i = 0; i < fields; ++i) {
    const std::string key = reader.TextOrBinary();
    if (key == "__ndarray__") {
      // The marker is always true. Validation is handled by Skip because the
      // ndarray fields we care about already make the envelope unambiguous.
      reader.Skip();
      marker = true;
    } else if (key == "data") {
      result.bytes = reader.Binary();
    } else if (key == "dtype") {
      result.dtype = reader.TextOrBinary();
    } else if (key == "shape") {
      const std::uint32_t rank = reader.ArraySize();
      result.shape.reserve(rank);
      for (std::uint32_t d = 0; d < rank; ++d) {
        result.shape.push_back(static_cast<std::size_t>(reader.Unsigned()));
      }
    } else {
      reader.Skip();
    }
  }
  if (!marker || result.dtype.empty() || result.shape.empty()) {
    throw ProtocolError("invalid msgpack-numpy ndarray envelope");
  }
  return result;
}

template <typename T>
std::vector<PolicyAction> ConvertActions(const NumpyArray& array) {
  if (array.shape.size() != 2 || array.shape[1] != kPolicyDof) {
    throw ProtocolError("OpenPI actions must have shape (N, 16)");
  }
  const std::size_t value_count = array.shape[0] * array.shape[1];
  if (array.bytes.size() != value_count * sizeof(T)) {
    throw ProtocolError("OpenPI action ndarray byte count does not match shape");
  }
  std::vector<PolicyAction> actions(array.shape[0]);
  for (std::size_t row = 0; row < actions.size(); ++row) {
    for (std::size_t column = 0; column < kPolicyDof; ++column) {
      T value{};
      const std::size_t offset = (row * kPolicyDof + column) * sizeof(T);
      std::memcpy(&value, array.bytes.data() + offset, sizeof(T));
      const double converted = static_cast<double>(value);
      if (!std::isfinite(converted)) {
        throw ProtocolError("OpenPI returned a non-finite action");
      }
      actions[row][column] = static_cast<float>(converted);
    }
  }
  return actions;
}

}  // namespace

std::vector<std::uint8_t> EncodeObservation(
    const Observation& observation) {
  Writer writer;
  writer.Map(3);
  writer.String("state");
  writer.NumpyFloat32(observation.state.data(), observation.state.size(),
                      {observation.state.size()});
  writer.String("images");
  writer.Map(3);
  writer.String("cam_high");
  writer.NumpyUInt8(observation.cam_high);
  writer.String("cam_left_wrist");
  writer.NumpyUInt8(observation.cam_left_wrist);
  writer.String("cam_right_wrist");
  writer.NumpyUInt8(observation.cam_right_wrist);
  writer.String("prompt");
  writer.String(observation.prompt);
  return writer.data();
}

std::vector<PolicyAction> DecodeActions(
    const std::vector<std::uint8_t>& payload) {
  Reader reader(payload);
  const std::uint32_t fields = reader.MapSize();
  bool found = false;
  NumpyArray action_array;
  for (std::uint32_t i = 0; i < fields; ++i) {
    const std::string key = reader.TextOrBinary();
    if (key == "actions") {
      action_array = ReadNumpyArray(reader);
      found = true;
    } else {
      reader.Skip();
    }
  }
  if (!reader.empty()) {
    throw ProtocolError("trailing bytes in OpenPI response");
  }
  if (!found) {
    throw ProtocolError("OpenPI response does not contain actions");
  }
  if (action_array.dtype == "<f4" || action_array.dtype == "=f4") {
    return ConvertActions<float>(action_array);
  }
  if (action_array.dtype == "<f8" || action_array.dtype == "=f8") {
    return ConvertActions<double>(action_array);
  }
  throw ProtocolError("unsupported OpenPI action dtype: " +
                      action_array.dtype);
}

void ValidateMessagePack(const std::vector<std::uint8_t>& payload) {
  Reader reader(payload);
  reader.Skip();
  if (!reader.empty()) {
    throw ProtocolError("trailing bytes in msgpack payload");
  }
}

namespace test_support {

std::vector<std::uint8_t> EncodeSyntheticActionResponse(
    const std::vector<PolicyAction>& actions, bool float64) {
  Writer writer;
  writer.Map(2);
  writer.String("actions");
  if (float64) {
    std::vector<double> values;
    values.reserve(actions.size() * kPolicyDof);
    for (const auto& action : actions) {
      for (float value : action) values.push_back(value);
    }
    writer.NumpyFloat64(values.data(), values.size(),
                        {actions.size(), kPolicyDof});
  } else {
    std::vector<float> values;
    values.reserve(actions.size() * kPolicyDof);
    for (const auto& action : actions) {
      values.insert(values.end(), action.begin(), action.end());
    }
    writer.NumpyFloat32(values.data(), values.size(),
                        {actions.size(), kPolicyDof});
  }
  writer.String("server_timing");
  writer.Map(2);
  writer.String("infer_ms");
  writer.Float64(12.5);
  writer.String("prev_total_ms");
  writer.Float64(14.0);
  return writer.data();
}

}  // namespace test_support
}  // namespace dr02_pro_inference
