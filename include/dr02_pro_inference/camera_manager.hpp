#pragma once

#include <array>
#include <memory>
#include <string>

#include "dr02_pro_inference/types.hpp"

namespace dr02_pro_inference {

struct CameraSnapshot {
  Clock::time_point captured_at{};
  ChwImage cam_high;
  ChwImage cam_left_wrist;
  ChwImage cam_right_wrist;
};

class CameraManager {
 public:
  CameraManager();
  ~CameraManager();

  CameraManager(const CameraManager&) = delete;
  CameraManager& operator=(const CameraManager&) = delete;

  bool Start();
  void Stop();
  bool Ready() const;
  bool GetLatest(CameraSnapshot& snapshot) const;
  std::string LastError() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace dr02_pro_inference
