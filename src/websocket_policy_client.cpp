#include "dr02_pro_inference/websocket_policy_client.hpp"

#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>

#include <chrono>
#include <stdexcept>
#include <utility>
#include <vector>

#include "dr02_pro_inference/openpi_protocol.hpp"

namespace dr02_pro_inference {
namespace beast = boost::beast;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;

class WebsocketPolicyClient::Impl {
 public:
  Impl(std::string host, std::uint16_t port)
      : host_(std::move(host)), port_(port) {}

  void Connect() {
    Close();
    tcp::resolver resolver(io_);
    const auto endpoints = resolver.resolve(host_, std::to_string(port_));
    websocket_ =
        std::make_unique<websocket::stream<beast::tcp_stream>>(io_);
    beast::get_lowest_layer(*websocket_).expires_after(
        std::chrono::seconds(5));
    beast::get_lowest_layer(*websocket_).connect(endpoints);

    websocket_->set_option(
        websocket::stream_base::timeout::suggested(beast::role_type::client));
    websocket_->read_message_max(64U * 1024U * 1024U);
    websocket_->binary(true);
    websocket_->handshake(host_ + ":" + std::to_string(port_), "/");

    const auto metadata = ReadBinaryFrame();
    ValidateMessagePack(metadata);
  }

  void Close() noexcept {
    if (!websocket_) return;
    try {
      if (websocket_->is_open()) {
        websocket_->close(websocket::close_code::normal);
      }
    } catch (...) {
    }
    websocket_.reset();
    io_.restart();
  }

  bool IsConnected() const {
    return websocket_ && websocket_->is_open();
  }

  ActionChunk Infer(const Observation& observation) {
    if (!IsConnected()) Connect();
    try {
      const auto request = EncodeObservation(observation);
      const auto started_at = Clock::now();
      websocket_->binary(true);
      websocket_->write(net::buffer(request));
      const auto response = ReadBinaryFrame();
      const auto finished_at = Clock::now();

      ActionChunk result;
      result.sequence = observation.sequence;
      result.observation_captured_at = observation.captured_at;
      result.round_trip_ms =
          std::chrono::duration<double, std::milli>(finished_at - started_at)
              .count();
      result.actions = DecodeActions(response);
      return result;
    } catch (...) {
      Close();
      throw;
    }
  }

 private:
  std::vector<std::uint8_t> ReadBinaryFrame() {
    beast::flat_buffer buffer;
    websocket_->read(buffer);
    std::vector<std::uint8_t> payload(buffer.size());
    net::buffer_copy(net::buffer(payload), buffer.data());
    if (websocket_->got_text()) {
      const std::string message(payload.begin(), payload.end());
      throw std::runtime_error("OpenPI server returned an error: " + message);
    }
    return payload;
  }

  std::string host_;
  std::uint16_t port_;
  net::io_context io_;
  std::unique_ptr<websocket::stream<beast::tcp_stream>> websocket_;
};

WebsocketPolicyClient::WebsocketPolicyClient(std::string host,
                                             std::uint16_t port)
    : impl_(std::make_unique<Impl>(std::move(host), port)) {}

WebsocketPolicyClient::~WebsocketPolicyClient() = default;

void WebsocketPolicyClient::Connect() { impl_->Connect(); }
void WebsocketPolicyClient::Close() { impl_->Close(); }
bool WebsocketPolicyClient::IsConnected() const { return impl_->IsConnected(); }
ActionChunk WebsocketPolicyClient::Infer(const Observation& observation) {
  return impl_->Infer(observation);
}

}  // namespace dr02_pro_inference
