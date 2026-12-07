#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "dr02_pro_inference/types.hpp"

namespace dr02_pro_inference {

class WebsocketPolicyClient {
 public:
  WebsocketPolicyClient(std::string host, std::uint16_t port);
  ~WebsocketPolicyClient();

  WebsocketPolicyClient(const WebsocketPolicyClient&) = delete;
  WebsocketPolicyClient& operator=(const WebsocketPolicyClient&) = delete;

  void Connect();
  void Close();
  bool IsConnected() const;
  ActionChunk Infer(const Observation& observation);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace dr02_pro_inference
