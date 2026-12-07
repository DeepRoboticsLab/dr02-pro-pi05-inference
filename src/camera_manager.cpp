#include "dr02_pro_inference/camera_manager.hpp"

#include <librealsense2/rs.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <thread>
#include <utility>

namespace dr02_pro_inference {
namespace {

constexpr int kCaptureFps = 30;
constexpr auto kMaxFrameAge = std::chrono::milliseconds(250);
constexpr auto kMaxCameraSkew = std::chrono::milliseconds(80);
constexpr auto kCameraStall = std::chrono::seconds(2);
constexpr auto kCameraRetry = std::chrono::seconds(2);
constexpr auto kCameraReportPeriod = std::chrono::seconds(5);

// Match the data-collection camera order: left wrist, right wrist, head.
constexpr std::array<const char*, 3> kCameraNames{
    "d405_left", "d405_right", "d435f"};
constexpr std::array<const char*, 3> kCameraSerials{
    "YOUR_LEFT_WRIST_SERIAL",
    "YOUR_RIGHT_WRIST_SERIAL",
    "YOUR_HEAD_SERIAL"};

ChwImage ToChw(const rs2::video_frame& frame) {
  constexpr std::size_t plane = kImageWidth * kImageHeight;
  ChwImage chw(kImageChannels * plane);
  const auto* rgb = static_cast<const std::uint8_t*>(frame.get_data());
  const int stride = frame.get_stride_in_bytes();
  for (int row = 0; row < kImageHeight; ++row) {
    const auto* pixels = rgb + row * stride;
    for (int column = 0; column < kImageWidth; ++column) {
      const auto pixel = row * kImageWidth + column;
      for (int channel = 0; channel < kImageChannels; ++channel) {
        chw[channel * plane + pixel] = pixels[column * kImageChannels + channel];
      }
    }
  }
  return chw;
}

}  // namespace

class CameraManager::Impl {
 public:
  ~Impl() { Stop(); }

  bool Start() {
    Stop();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto& image : images_) image.clear();
      frame_times_.fill(Clock::time_point{});
      last_error_.clear();
    }
    online_.fill(false);
    received_frame_.fill(false);
    last_frame_at_.fill(Clock::time_point{});
    retry_at_.fill(Clock::now());
    frame_counts_.fill(0);
    ready_.store(false);
    running_.store(true);
    try {
      thread_ = std::thread(&Impl::Loop, this);
    } catch (const std::exception& error) {
      running_.store(false);
      SetError(std::string("failed to start camera worker: ") + error.what());
      return false;
    }
    return true;
  }

  void Stop() {
    running_.store(false);
    if (thread_.joinable()) thread_.join();
    StopPipelines();
    ready_.store(false);
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& image : images_) image.clear();
    frame_times_.fill(Clock::time_point{});
  }

  bool Ready() const { return ready_.load(); }

  bool GetLatest(CameraSnapshot& snapshot) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (!FramesReadyLocked(now)) return false;
    const auto minimum = *std::min_element(frame_times_.begin(),
                                           frame_times_.end());
    // Camera array: left wrist, right wrist, head/high.
    snapshot.captured_at = minimum;
    snapshot.cam_left_wrist = images_[0];
    snapshot.cam_right_wrist = images_[1];
    snapshot.cam_high = images_[2];
    return true;
  }

  std::string LastError() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_error_;
  }

 private:
  void Loop() {
    auto next_report = Clock::now() + kCameraReportPeriod;
    while (running_.load()) {
      const auto now = Clock::now();
      for (std::size_t index = 0; index < pipelines_.size(); ++index) {
        if (!online_[index] && now >= retry_at_[index]) {
          TryStartCamera(index);
        }
      }

      bool received_any = false;
      for (std::size_t index = 0; index < pipelines_.size(); ++index) {
        if (!online_[index]) continue;
        received_any = PollCamera(index) || received_any;
        if (online_[index] &&
            Clock::now() - last_frame_at_[index] >= kCameraStall) {
          MarkCameraOffline(index, "no valid RGB frame for 2 seconds");
        }
      }

      UpdateReadiness(Clock::now());
      if (Clock::now() >= next_report) {
        ReportStatus();
        next_report = Clock::now() + kCameraReportPeriod;
      }
      if (!received_any) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }

  void TryStartCamera(std::size_t index) {
    retry_at_[index] = Clock::now() + kCameraRetry;
    try {
      auto pipeline = std::make_unique<rs2::pipeline>();
      rs2::config config;
      config.enable_device(kCameraSerials[index]);
      config.enable_stream(RS2_STREAM_COLOR, kImageWidth, kImageHeight,
                           RS2_FORMAT_RGB8, kCaptureFps);
      const auto profile = pipeline->start(config);
      for (auto&& sensor : profile.get_device().query_sensors()) {
        // Frames are timestamped with the local steady clock. Avoid depending
        // on UVC metadata, which is not needed by this client and can be
        // unavailable on some RealSense setups.
        if (sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE)) {
          sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1.0F);
        }
      }
      pipelines_[index] = std::move(pipeline);
      online_[index] = true;
      received_frame_[index] = false;
      frame_counts_[index] = 0;
      last_frame_at_[index] = Clock::now();
      ClearCamera(index);
      std::cout << "[camera] " << kCameraNames[index] << " online ("
                << kCameraSerials[index] << "); waiting for RGB frames"
                << std::endl;
    } catch (const std::exception& error) {
      pipelines_[index].reset();
      online_[index] = false;
      received_frame_[index] = false;
      last_frame_at_[index] = Clock::time_point{};
      ClearCamera(index);
      SetError(std::string(kCameraNames[index]) + " start failed: " +
               error.what());
    }
  }

  bool PollCamera(std::size_t index) {
    try {
      rs2::frameset frames;
      if (!pipelines_[index] ||
          !pipelines_[index]->poll_for_frames(&frames)) {
        return false;
      }
      const rs2::video_frame color = frames.get_color_frame();
      if (!color || !color.get_data() || color.get_width() != kImageWidth ||
          color.get_height() != kImageHeight) {
        return false;
      }

      const auto captured_at = Clock::now();
      ChwImage image = ToChw(color);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        images_[index] = std::move(image);
        frame_times_[index] = captured_at;
      }
      last_frame_at_[index] = captured_at;
      ++frame_counts_[index];
      if (!received_frame_[index]) {
        received_frame_[index] = true;
        std::cout << "[camera] " << kCameraNames[index]
                  << " first RGB frame " << color.get_width() << 'x'
                  << color.get_height()
                  << " frame_number=" << color.get_frame_number()
                  << std::endl;
      }
      return true;
    } catch (const std::exception& error) {
      MarkCameraOffline(index, error.what());
      return false;
    }
  }

  void MarkCameraOffline(std::size_t index, const std::string& reason) {
    if (!online_[index]) return;
    std::cerr << "[camera] " << kCameraNames[index] << " offline: " << reason
              << "; retrying in 2 seconds" << std::endl;
    StopCamera(index);
    retry_at_[index] = Clock::now() + kCameraRetry;
    ready_.store(false);
  }

  void StopCamera(std::size_t index) noexcept {
    if (pipelines_[index]) {
      try {
        pipelines_[index]->stop();
      } catch (...) {
      }
      pipelines_[index].reset();
    }
    online_[index] = false;
    received_frame_[index] = false;
    last_frame_at_[index] = Clock::time_point{};
    frame_counts_[index] = 0;
    ClearCamera(index);
  }

  void ClearCamera(std::size_t index) {
    std::lock_guard<std::mutex> lock(mutex_);
    images_[index].clear();
    frame_times_[index] = Clock::time_point{};
  }

  bool FramesReadyLocked(Clock::time_point now) const {
    if (std::any_of(images_.begin(), images_.end(),
                    [](const auto& image) { return image.empty(); }) ||
        std::any_of(frame_times_.begin(), frame_times_.end(),
                    [](Clock::time_point time) {
                      return time == Clock::time_point{};
                    })) {
      return false;
    }
    const auto minimum =
        *std::min_element(frame_times_.begin(), frame_times_.end());
    const auto maximum =
        *std::max_element(frame_times_.begin(), frame_times_.end());
    return now - minimum <= kMaxFrameAge &&
           maximum - minimum <= kMaxCameraSkew;
  }

  void UpdateReadiness(Clock::time_point now) {
    bool all_fresh = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      all_fresh = FramesReadyLocked(now);
    }
    const bool was_ready = ready_.exchange(all_fresh);
    if (all_fresh && !was_ready) {
      std::cout << "[camera] all three cameras ready" << std::endl;
    } else if (!all_fresh && was_ready) {
      std::cerr << "[camera] synchronized frames unavailable" << std::endl;
    }
  }

  void ReportStatus() const {
    if (ready_.load()) return;
    std::cout << "[camera] waiting: ";
    for (std::size_t index = 0; index < pipelines_.size(); ++index) {
      if (index != 0) std::cout << ", ";
      std::cout << kCameraNames[index] << '='
                << (online_[index] ? "online" : "retry")
                << "/frames=" << frame_counts_[index];
    }
    std::cout << std::endl;
  }

  void StopPipelines() noexcept {
    for (std::size_t index = 0; index < pipelines_.size(); ++index) {
      StopCamera(index);
    }
  }

  void SetError(std::string error) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_error_ = std::move(error);
    }
    std::cerr << "[camera] " << LastError() << std::endl;
  }

  std::array<std::unique_ptr<rs2::pipeline>, 3> pipelines_;
  std::array<bool, 3> online_{};
  std::array<bool, 3> received_frame_{};
  std::array<Clock::time_point, 3> last_frame_at_{};
  std::array<Clock::time_point, 3> retry_at_{};
  std::array<std::uint64_t, 3> frame_counts_{};
  mutable std::mutex mutex_;
  std::array<ChwImage, 3> images_;
  std::array<Clock::time_point, 3> frame_times_{};
  std::string last_error_;
  std::atomic<bool> running_{false};
  std::atomic<bool> ready_{false};
  std::thread thread_;
};

CameraManager::CameraManager() : impl_(std::make_unique<Impl>()) {}
CameraManager::~CameraManager() = default;
bool CameraManager::Start() { return impl_->Start(); }
void CameraManager::Stop() { impl_->Stop(); }
bool CameraManager::Ready() const { return impl_->Ready(); }
bool CameraManager::GetLatest(CameraSnapshot& snapshot) const {
  return impl_->GetLatest(snapshot);
}
std::string CameraManager::LastError() const { return impl_->LastError(); }

}  // namespace dr02_pro_inference
