#include "sensor_faults.hpp"
#include <algorithm>
#include <atomic>
#include <limits>

namespace drone {
namespace {
std::array<std::atomic<int>, 3> g_camera_modes{};
std::atomic<bool> g_tof_failed{false};
int ModeInt(CameraBlankMode mode) { return static_cast<int>(mode); }
bool ValidMode(int mode) { return mode >= 0 && mode <= 2; }
}  // namespace

void SetCameraBlankMode(int index, CameraBlankMode mode) {
  if (index < 0 || index >= 3) return;
  const int value = ModeInt(mode);
  if (!ValidMode(value)) return;
  g_camera_modes[index].store(value, std::memory_order_relaxed);
}

CameraBlankMode GetCameraBlankMode(int index) {
  if (index < 0 || index >= 3) return CameraBlankMode::Normal;
  const int value = g_camera_modes[index].load(std::memory_order_relaxed);
  return ValidMode(value) ? static_cast<CameraBlankMode>(value) : CameraBlankMode::Normal;
}

void SetTofFault(bool failed) { g_tof_failed.store(failed, std::memory_order_relaxed); }
bool GetTofFault() { return g_tof_failed.load(std::memory_order_relaxed); }

SensorFaultState GetSensorFaultState() {
  SensorFaultState state;
  for (int i = 0; i < 3; ++i) state.cameras[i] = GetCameraBlankMode(i);
  state.tof_failed = GetTofFault();
  return state;
}

void ApplyCameraFault(CameraFrame& frame, CameraBlankMode mode) {
  if (mode == CameraBlankMode::Normal) return;
  const uint8_t value = mode == CameraBlankMode::White ? 255 : 0;
  std::fill(frame.gray.begin(), frame.gray.end(), value);
  for (size_t i = 0; i + 2 < frame.rgb.size(); i += 3) {
    frame.rgb[i] = frame.rgb[i + 1] = frame.rgb[i + 2] = value;
  }
  std::fill(frame.depth.begin(), frame.depth.end(), std::numeric_limits<float>::infinity());
}

void ApplyTofFault(TofFrame& frame) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::fill(frame.ranges.begin(), frame.ranges.end(), nan);
  std::fill(frame.valid.begin(), frame.valid.end(), 0);
  for (auto& point : frame.points) point = {nan, nan, nan};
}
}  // namespace drone
