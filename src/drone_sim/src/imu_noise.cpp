#include "imu_noise.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace drone {
namespace {
void RequireNonNegative(double value, const char* name) {
  if (!std::isfinite(value) || value < 0) {
    throw std::invalid_argument(std::string("IMU noise ") + name + " must be finite and non-negative");
  }
}
void RequirePositive(double value, const char* name) {
  if (!std::isfinite(value) || value <= 0) {
    throw std::invalid_argument(std::string("IMU noise ") + name + " must be finite and positive");
  }
}
double Quantize(double value, double resolution) {
  return resolution > 0 ? std::round(value / resolution) * resolution : value;
}
double Clip(double value, double range) {
  return range > 0 ? std::clamp(value, -range, range) : value;
}
}  // namespace

MemsImuNoise::MemsImuNoise() { Configure(ImuNoiseConfig{}); }
MemsImuNoise::MemsImuNoise(const ImuNoiseConfig& config) { Configure(config); }

void MemsImuNoise::Configure(const ImuNoiseConfig& config) {
  RequireNonNegative(config.gyro_noise_density, "gyro_noise_density");
  RequireNonNegative(config.accel_noise_density, "accel_noise_density");
  RequireNonNegative(config.gyro_turn_on_bias_std, "gyro_turn_on_bias_std");
  RequireNonNegative(config.accel_turn_on_bias_std, "accel_turn_on_bias_std");
  RequireNonNegative(config.gyro_bias_instability, "gyro_bias_instability");
  RequireNonNegative(config.accel_bias_instability, "accel_bias_instability");
  RequirePositive(config.gyro_bias_tau, "gyro_bias_tau");
  RequirePositive(config.accel_bias_tau, "accel_bias_tau");
  RequireNonNegative(config.gyro_scale_error, "gyro_scale_error");
  RequireNonNegative(config.accel_scale_error, "accel_scale_error");
  RequireNonNegative(config.gyro_quantization, "gyro_quantization");
  RequireNonNegative(config.accel_quantization, "accel_quantization");
  RequireNonNegative(config.gyro_range, "gyro_range");
  RequireNonNegative(config.accel_range, "accel_range");
  config_ = config;
  Reset();
}

void MemsImuNoise::Reset() {
  uint64_t seed = config_.seed;
  if (seed == 0) {
    std::random_device device;
    seed = (uint64_t(device()) << 32) ^ uint64_t(device());
  }
  rng_.seed(seed);
  for (int k = 0; k < 3; ++k) {
    gyro_turn_on_[k] = normal_(rng_) * config_.gyro_turn_on_bias_std;
    accel_turn_on_[k] = normal_(rng_) * config_.accel_turn_on_bias_std;
    gyro_bias_[k] = 0;
    accel_bias_[k] = 0;
    gyro_scale_[k] = 1 + normal_(rng_) * config_.gyro_scale_error;
    accel_scale_[k] = 1 + normal_(rng_) * config_.accel_scale_error;
  }
}

void MemsImuNoise::Apply(const double gyro_in[3], const double accel_in[3], double dt,
                         double gyro_out[3], double accel_out[3]) {
  if (!config_.enabled) {
    for (int k = 0; k < 3; ++k) {
      gyro_out[k] = gyro_in[k];
      accel_out[k] = accel_in[k];
    }
    return;
  }
  RequirePositive(dt, "sample interval");
  const double gyro_phi = std::exp(-dt / config_.gyro_bias_tau);
  const double accel_phi = std::exp(-dt / config_.accel_bias_tau);
  const double gyro_drive = config_.gyro_bias_instability * std::sqrt(std::max(0.0, 1 - gyro_phi * gyro_phi));
  const double accel_drive = config_.accel_bias_instability * std::sqrt(std::max(0.0, 1 - accel_phi * accel_phi));
  const double gyro_white_std = config_.gyro_noise_density / std::sqrt(dt);
  const double accel_white_std = config_.accel_noise_density / std::sqrt(dt);
  for (int k = 0; k < 3; ++k) {
    gyro_bias_[k] = gyro_phi * gyro_bias_[k] + gyro_drive * normal_(rng_);
    accel_bias_[k] = accel_phi * accel_bias_[k] + accel_drive * normal_(rng_);
    const double gyro = gyro_in[k] * gyro_scale_[k] + gyro_turn_on_[k] + gyro_bias_[k] +
                        gyro_white_std * normal_(rng_);
    const double accel = accel_in[k] * accel_scale_[k] + accel_turn_on_[k] + accel_bias_[k] +
                         accel_white_std * normal_(rng_);
    gyro_out[k] = Clip(Quantize(gyro, config_.gyro_quantization), config_.gyro_range);
    accel_out[k] = Clip(Quantize(accel, config_.accel_quantization), config_.accel_range);
  }
}
}  // namespace drone
