#pragma once
#include <mujoco/mujoco.h>
#include <vector>
#include <cstdint>

namespace drone
{
 struct CameraFrame
 {
  double time;
  int width, height;
  std::vector<uint8_t> rgb, gray;
  std::vector<float> depth;
  double fx, fy, cx, cy;
 };

 class CameraRenderer
 {
 public:
  CameraRenderer();
  ~CameraRenderer() = default; // GL resources must be released explicitly on the context's thread.
  bool Render(const mjModel*, mjData*, int width, int height, CameraFrame&, int camera_id = -1);
  void Release();

 private:
  mjvScene scene_{};
  mjrContext context_{};
  bool valid_ = false;
  const mjModel* model_ = nullptr;
  int width_ = 0, height_ = 0;
 };
}
