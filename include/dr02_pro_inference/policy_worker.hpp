#pragma once

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "dr02_pro_inference/types.hpp"
#include "dr02_pro_inference/websocket_policy_client.hpp"

namespace dr02_pro_inference {

class PolicyWorker {
 public:
  PolicyWorker(std::string host, std::uint16_t port);
  ~PolicyWorker();

  PolicyWorker(const PolicyWorker&) = delete;
  PolicyWorker& operator=(const PolicyWorker&) = delete;

  void Start();
  void Stop();
  void Submit(Observation observation);
  bool TryTakeLatest(ActionChunk& chunk);
  bool Busy() const;
  std::string LastError() const;

 private:
  void Loop();

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  WebsocketPolicyClient client_;
  std::optional<Observation> pending_;
  std::optional<ActionChunk> latest_;
  std::string last_error_;
  bool running_{false};
  bool busy_{false};
  std::thread thread_;
};

}  // namespace dr02_pro_inference
