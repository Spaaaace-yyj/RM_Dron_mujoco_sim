#pragma once
#include <array>
#include <cstdint>
#include <random>

namespace drone {

// Error model for a 6-axis MEMS IMU, expressed in the IMU sensor frame.
// White noise uses continuous-time noise densities so the resulting sample
// variance does not depend on the physics step size. Bias instability is a
// first-order Gauss-Markov process; turn-on bias, scale error and RNG state are
// redrawn/reseeded by Reset(). Defaults are datasheet-like consumer MEMS values
// (for example BMI088); they are not a calibration of a specific device.
struct ImuNoiseConfig {
  bool enabled = true;
  // 0 = pick a fresh random seed on every Reset(); otherwise deterministic.
  uint32_t seed = 0;

  // White noise densities (rate noise density / velocity random walk).
  double gyro_noise_density = 2.4e-4;   // rad/s/sqrt(Hz)
  double accel_noise_density = 1.72e-3; // m/s^2/sqrt(Hz)

  // Turn-on bias, drawn once per Reset().
  double gyro_turn_on_bias_std = 2.0e-3;  // rad/s
  double accel_turn_on_bias_std = 5.0e-2; // m/s^2

  // In-run bias instability (stationary standard deviation and correlation time).
  double gyro_bias_instability = 2.0e-4; // rad/s
  double accel_bias_instability = 1.0e-2; // m/s^2
  double gyro_bias_tau = 60.0;           // s
  double accel_bias_tau = 60.0;          // s

  // Relative scale-factor error, drawn once per axis per Reset().
  double gyro_scale_error = 2.0e-3;
  double accel_scale_error = 2.0e-3;

  // Per-sample LSB resolution, 0 disables quantization.
  double gyro_quantization = 1.0e-3;  // rad/s (~0.057 deg/s)
  double accel_quantization = 5.0e-3; // m/s^2 (~0.5 mg)

  // Saturation limits, <= 0 disables clipping.
  double gyro_range = 34.9;  // rad/s (~2000 deg/s)
  double accel_range = 157.0; // m/s^2 (~16 g)
};

class MemsImuNoise {
 public:
  MemsImuNoise();
  explicit MemsImuNoise(const ImuNoiseConfig& config);

  // Validates and stores config, then calls Reset().
  void Configure(const ImuNoiseConfig& config);
  void Reset();

  // Adds noise/errors to one raw sample. dt is the sample interval in seconds.
  // A disabled model copies the inputs unchanged.
  void Apply(const double gyro_in[3], const double accel_in[3], double dt,
             double gyro_out[3], double accel_out[3]);

  bool Enabled() const { return config_.enabled; }
  const ImuNoiseConfig& Config() const { return config_; }

 private:
  ImuNoiseConfig config_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::array<double, 3> gyro_turn_on_{};
  std::array<double, 3> accel_turn_on_{};
  std::array<double, 3> gyro_bias_{};
  std::array<double, 3> accel_bias_{};
  std::array<double, 3> gyro_scale_{{1.0, 1.0, 1.0}};
  std::array<double, 3> accel_scale_{{1.0, 1.0, 1.0}};
};

}  // namespace drone
