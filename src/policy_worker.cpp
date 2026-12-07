#include "dr02_pro_inference/policy_worker.hpp"

#include <chrono>
#include <exception>
#include <utility>

namespace dr02_pro_inference {

PolicyWorker::PolicyWorker(std::string host, std::uint16_t port)
    : client_(std::move(host), port) {}

PolicyWorker::~PolicyWorker() { Stop(); }

void PolicyWorker::Start() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_) return;
  running_ = true;
  thread_ = std::thread(&PolicyWorker::Loop, this);
}

void PolicyWorker::Stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) return;
    running_ = false;
    pending_.reset();
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  client_.Close();
}

void PolicyWorker::Submit(Observation observation) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) return;
    // Latest-only queue prevents stale observations from accumulating.
    pending_ = std::move(observation);
  }
  cv_.notify_one();
}

bool PolicyWorker::TryTakeLatest(ActionChunk& chunk) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!latest_) return false;
  chunk = std::move(*latest_);
  latest_.reset();
  return true;
}

bool PolicyWorker::Busy() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return busy_ || pending_.has_value();
}

std::string PolicyWorker::LastError() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

void PolicyWorker::Loop() {
  while (true) {
    Observation observation;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] { return !running_ || pending_.has_value(); });
      if (!running_) return;
      observation = std::move(*pending_);
      pending_.reset();
      busy_ = true;
    }

    bool failed = false;
    try {
      ActionChunk result = client_.Infer(observation);
      std::lock_guard<std::mutex> lock(mutex_);
      latest_ = std::move(result);
      last_error_.clear();
    } catch (const std::exception& error) {
      failed = true;
      std::lock_guard<std::mutex> lock(mutex_);
      last_error_ = error.what();
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      busy_ = false;
    }
    if (failed) {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, std::chrono::seconds(1),
                   [this] { return !running_; });
      if (!running_) return;
    }
  }
}

}  // namespace dr02_pro_inference
