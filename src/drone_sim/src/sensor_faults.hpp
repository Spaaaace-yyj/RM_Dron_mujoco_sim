#pragma once
#include <array>
#include "camera_renderer.hpp"
#include "sensor_rig.hpp"

namespace drone {

// Per-camera failure mode. Index 0/1/2 = stereo_left/stereo_right/mono.
// Normal keeps the rendered image; White/Black replace every pixel while the
// topic, frame_id, size, timestamp and CameraInfo stay unchanged.
enum class CameraBlankMode { Normal = 0, White = 1, Black = 2 };

struct SensorFaultState {
  std::array<CameraBlankMode, 3> cameras{
      CameraBlankMode::Normal, CameraBlankMode::Normal, CameraBlankMode::Normal};
  bool tof_failed = false;
};

// Thread-safe UI/ROS shared state. The UI thread writes it; the physics and
// render threads read snapshots. Fault state only changes published sensor
// payloads, never the physics simulation or control inputs.
void SetCameraBlankMode(int index, CameraBlankMode mode);
CameraBlankMode GetCameraBlankMode(int index);
void SetTofFault(bool failed);
bool GetTofFault();
SensorFaultState GetSensorFaultState();

// Replace the frame contents with the configured failure output. RGB and gray
// become all 0 or all 255; depth has no valid return (+Inf).
void ApplyCameraFault(CameraFrame& frame, CameraBlankMode mode);
// ToF failure uses the same representation as overrange/no-return:
// range and points are NaN, valid is 0. CameraInfo metadata is untouched.
void ApplyTofFault(TofFrame& frame);

}  // namespace drone
