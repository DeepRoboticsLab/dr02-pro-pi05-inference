#include "dr02_pro_inference/camera_manager.hpp"

namespace dr02_pro_inference {

class CameraManager::Impl {};

CameraManager::CameraManager() : impl_(std::make_unique<Impl>()) {}
CameraManager::~CameraManager() = default;
bool CameraManager::Start() { return false; }
void CameraManager::Stop() {}
bool CameraManager::Ready() const { return false; }
bool CameraManager::GetLatest(CameraSnapshot&) const { return false; }
std::string CameraManager::LastError() const {
  return "this binary was built without librealsense2";
}

}  // namespace dr02_pro_inference
