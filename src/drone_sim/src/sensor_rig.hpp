#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace drone {

// All configured poses map sensor optical coordinates into base_link (FLU).
// Optical axes: X right, Y down, Z forward. Quaternions use ROS xyzw order.
struct SensorPose {
  std::array<double, 3> position{};
  std::array<double, 4> quaternion_xyzw{0, 0, 0, 1};
};
struct RigCamera {
  std::string name;
  SensorPose pose;
  double fovy_deg = 80;
};
struct RigConfig {
  std::string base_body = "drone";
  std::array<RigCamera, 3> cameras;
  std::string tof_site = "tof";
  SensorPose tof_pose;
  int tof_rows = 8, tof_cols = 8;
  double tof_fov_x_deg = 45, tof_fov_y_deg = 45;
  double tof_min_range = 0.05, tof_max_range = 4;
  bool tof_include_visual_geoms = false;
  static RigConfig Default();
};
struct TofFrame {
  double time = 0;
  int rows = 0, cols = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  std::vector<float> ranges;                  // Euclidean ray lengths, NaN if invalid.
  std::vector<uint8_t> valid;                 // 255 valid, 0 invalid.
  std::vector<std::array<float, 3>> points;   // Optical frame; invalid points are NaN.
};

// Deadline scheduling preserves the requested mean rate for non-integral steps,
// never invents samples for missed deadlines, and resets after time rollback.
class SampleClock {
 public:
  bool Due(double time, double hz);
  void Reset();
 private:
  double next_ = -1, last_ = -1;
};

class SensorRig {
 public:
  // Called while the simulation mutex is held, before rendering/observations.
  void Configure(mjModel*, mjData*, const RigConfig&);
  TofFrame SampleTof(const mjModel*, const mjData*) const;
  SensorPose CameraExtrinsic(const mjData*, int index) const;
  SensorPose SiteExtrinsic(const mjModel*, const mjData*, int site) const;
  double StereoBaseline() const;
  int CameraId(int index) const { return cameras_.at(index); }
  int BaseBody() const { return base_; }
  bool Ready() const { return base_ >= 0; }
  const RigConfig& Config() const { return config_; }
 private:
  int base_ = -1, tof_ = -1;
  std::array<int, 3> cameras_{-1, -1, -1};
  RigConfig config_;
  std::vector<std::array<mjtNum, 3>> rays_;
  std::vector<int> ray_geoms_;
};
}  // namespace drone
