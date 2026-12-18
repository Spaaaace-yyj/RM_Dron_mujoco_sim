#include "sensor_faults.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace {
void Require(bool ok, const std::string& what) {
  if (!ok) throw std::runtime_error(what);
}

void RequireAll(const std::vector<uint8_t>& data, uint8_t value, const std::string& what) {
  for (uint8_t v : data) Require(v == value, what);
}

void TestState() {
  for (int i = 0; i < 3; ++i) Require(drone::GetCameraBlankMode(i) == drone::CameraBlankMode::Normal,
                                      "default camera mode");
  Require(!drone::GetTofFault(), "default ToF mode");
  drone::SetCameraBlankMode(0, drone::CameraBlankMode::White);
  drone::SetCameraBlankMode(2, drone::CameraBlankMode::Black);
  drone::SetTofFault(true);
  auto state = drone::GetSensorFaultState();
  Require(state.cameras[0] == drone::CameraBlankMode::White, "camera 0 white");
  Require(state.cameras[1] == drone::CameraBlankMode::Normal, "camera 1 normal");
  Require(state.cameras[2] == drone::CameraBlankMode::Black, "camera 2 black");
  Require(state.tof_failed, "ToF fault");
  drone::SetCameraBlankMode(0, drone::CameraBlankMode::Normal);
  drone::SetCameraBlankMode(2, drone::CameraBlankMode::Normal);
  drone::SetTofFault(false);
}

void TestCameraPayloads() {
  drone::CameraFrame frame;
  frame.gray.assign(4, 42);
  frame.rgb.assign(12, 7);
  frame.depth.assign(4, 1.5f);
  drone::ApplyCameraFault(frame, drone::CameraBlankMode::Normal);
  RequireAll(frame.gray, 42, "normal leaves gray");
  RequireAll(frame.rgb, 7, "normal leaves rgb");
  for (float d : frame.depth) Require(d == 1.5f, "normal leaves depth");

  drone::ApplyCameraFault(frame, drone::CameraBlankMode::White);
  RequireAll(frame.gray, 255, "white gray");
  RequireAll(frame.rgb, 255, "white rgb");
  for (float d : frame.depth) Require(std::isinf(d) && d > 0, "white depth invalid");

  frame.gray.assign(4, 11);
  frame.rgb.assign(12, 99);
  frame.depth.assign(4, 2.0f);
  drone::ApplyCameraFault(frame, drone::CameraBlankMode::Black);
  RequireAll(frame.gray, 0, "black gray");
  RequireAll(frame.rgb, 0, "black rgb");
  for (float d : frame.depth) Require(std::isinf(d) && d > 0, "black depth invalid");
}

void TestTofPayload() {
  drone::TofFrame frame;
  frame.ranges = {1.0f, 2.0f};
  frame.valid = {255, 255};
  frame.points = {{1, 1, 1}, {2, 2, 2}};
  drone::ApplyTofFault(frame);
  for (float r : frame.ranges) Require(std::isnan(r), "ToF range NaN");
  RequireAll(frame.valid, 0, "ToF valid 0");
  for (const auto& p : frame.points) {
    for (float v : p) Require(std::isnan(v), "ToF point NaN");
  }
}
}  // namespace

int main() {
  try {
    TestState();
    TestCameraPayloads();
    TestTofPayload();
    std::puts("PASS sensor fault payloads");
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL: %s\n", e.what());
    return 1;
  }
}
