#include "imu_noise.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace {
void Require(bool ok, const std::string& what) {
  if (!ok) throw std::runtime_error(what);
}

drone::ImuNoiseConfig ZeroConfig(uint32_t seed = 7) {
  drone::ImuNoiseConfig c;
  c.enabled = true;
  c.seed = seed;
  c.gyro_noise_density = c.accel_noise_density = 0;
  c.gyro_turn_on_bias_std = c.accel_turn_on_bias_std = 0;
  c.gyro_bias_instability = c.accel_bias_instability = 0;
  c.gyro_bias_tau = c.accel_bias_tau = 1;
  c.gyro_scale_error = c.accel_scale_error = 0;
  c.gyro_quantization = c.accel_quantization = 0;
  c.gyro_range = c.accel_range = 0;
  return c;
}

void TestDisabled() {
  drone::ImuNoiseConfig c = ZeroConfig();
  c.enabled = false;
  drone::MemsImuNoise noise(c);
  const double g[3] = {1, 2, 3}, a[3] = {4, 5, 6};
  double go[3], ao[3];
  noise.Apply(g, a, 0.002, go, ao);
  for (int k = 0; k < 3; ++k) {
    Require(go[k] == g[k], "disabled gyro copy");
    Require(ao[k] == a[k], "disabled accel copy");
  }
}

void TestZeroError() {
  drone::MemsImuNoise noise(ZeroConfig());
  const double g[3] = {1, -2, 3}, a[3] = {4, 5, -6};
  double go[3], ao[3];
  noise.Apply(g, a, 0.002, go, ao);
  for (int k = 0; k < 3; ++k) {
    Require(std::abs(go[k] - g[k]) < 1e-15, "zero-error gyro passthrough");
    Require(std::abs(ao[k] - a[k]) < 1e-15, "zero-error accel passthrough");
  }
}

void TestDeterministicSeed() {
  drone::ImuNoiseConfig c;
  c.seed = 12345;
  drone::MemsImuNoise first(c), second(c);
  const double g[3] = {.01, .02, .03}, a[3] = {.1, .2, .3};
  for (int i = 0; i < 1000; ++i) {
    double g1[3], a1[3], g2[3], a2[3];
    first.Apply(g, a, 0.002, g1, a1);
    second.Apply(g, a, 0.002, g2, a2);
    for (int k = 0; k < 3; ++k) {
      Require(g1[k] == g2[k] && a1[k] == a2[k], "fixed seed reproducibility");
    }
  }
  first.Reset();
  double g3[3], a3[3], g4[3], a4[3];
  first.Apply(g, a, 0.002, g3, a3);
  second.Reset();
  second.Apply(g, a, 0.002, g4, a4);
  for (int k = 0; k < 3; ++k) {
    Require(g3[k] == g4[k] && a3[k] == a4[k], "reset with fixed seed reproducibility");
  }
}

void TestWhiteNoiseDensity() {
  const uint32_t seed = 1;
  const double dt = 0.002, density = 0.01;
  const int count = 200000;
  drone::ImuNoiseConfig c = ZeroConfig(seed);
  c.gyro_noise_density = density;
  drone::MemsImuNoise noise(c);
  const double zeros[3] = {0, 0, 0};
  double sum[3] = {0, 0, 0}, square[3] = {0, 0, 0};
  for (int i = 0; i < count; ++i) {
    double g[3], a[3];
    noise.Apply(zeros, zeros, dt, g, a);
    for (int k = 0; k < 3; ++k) {
      sum[k] += g[k];
      square[k] += g[k] * g[k];
    }
  }
  const double expected = density / std::sqrt(dt);
  for (int k = 0; k < 3; ++k) {
    const double mean = sum[k] / count;
    const double rms = std::sqrt(square[k] / count);
    Require(std::abs(rms - expected) / expected < 0.02, "gyro white noise density");
    Require(std::abs(mean) < expected / std::sqrt(double(count)) * 6, "gyro white noise mean");
  }
}

void TestTurnOnBiasAndScale() {
  drone::ImuNoiseConfig c = ZeroConfig(5);
  c.gyro_turn_on_bias_std = 0.5;
  c.gyro_scale_error = 0.01;
  drone::MemsImuNoise noise(c);
  double first[3], last[3];
  const double input[3] = {1, 2, 3}, zeros[3] = {0, 0, 0};
  noise.Apply(input, zeros, 0.002, first, last);
  for (int i = 0; i < 1000; ++i) {
    double g[3], a[3];
    noise.Apply(input, zeros, 0.002, g, a);
    for (int k = 0; k < 3; ++k) Require(g[k] == first[k], "turn-on bias and scale are constant");
  }
  for (int k = 0; k < 3; ++k) {
    Require(std::isfinite(first[k]), "finite turn-on bias");
    // Turn-on bias can move the output, but the scale term keeps it near the input.
    Require(std::abs(first[k] - input[k]) < 2.0, "scale error magnitude");
  }
}

void TestBiasInstability() {
  const double dt = 0.01, sigma = 0.01, tau = 2.0;
  const int count = 100000;
  drone::ImuNoiseConfig c = ZeroConfig(9);
  c.gyro_bias_instability = sigma;
  c.gyro_bias_tau = tau;
  drone::MemsImuNoise noise(c);
  const double zeros[3] = {0, 0, 0};
  double sum[3] = {0, 0, 0}, square[3] = {0, 0, 0};
  for (int i = 0; i < count; ++i) {
    double g[3], a[3];
    noise.Apply(zeros, zeros, dt, g, a);
    for (int k = 0; k < 3; ++k) {
      sum[k] += g[k];
      square[k] += g[k] * g[k];
    }
  }
  for (int k = 0; k < 3; ++k) {
    const double mean = sum[k] / count;
    const double rms = std::sqrt(square[k] / count);
    Require(std::abs(rms - sigma) / sigma < 0.2, "bias instability stationary std");
    Require(std::abs(mean) < sigma * 0.2, "bias instability mean");
  }
}

void TestQuantizationAndSaturation() {
  drone::ImuNoiseConfig c = ZeroConfig();
  c.gyro_quantization = 0.01;
  c.accel_range = 10.0;
  drone::MemsImuNoise noise(c);
  const double gyro[3] = {0.123456, -0.0712, 0.0};
  const double accel[3] = {100, -100, 3};
  double go[3], ao[3];
  noise.Apply(gyro, accel, 0.002, go, ao);
  Require(std::abs(go[0] - 0.12) < 1e-12, "gyro quantization");
  Require(std::abs(go[1] + 0.07) < 1e-12, "gyro negative quantization");
  Require(std::abs(go[2]) < 1e-12, "zero quantization");
  Require(ao[0] == 10.0 && ao[1] == -10.0 && ao[2] == 3.0, "accel saturation and passthrough");
}

void TestInvalidConfig() {
  bool threw = false;
  try {
    drone::ImuNoiseConfig c = ZeroConfig();
    c.gyro_noise_density = -1;
    drone::MemsImuNoise bad(c);
  } catch (const std::invalid_argument&) { threw = true; }
  Require(threw, "negative density rejected");
  threw = false;
  try {
    drone::ImuNoiseConfig c = ZeroConfig();
    c.accel_bias_tau = 0;
    drone::MemsImuNoise bad(c);
  } catch (const std::invalid_argument&) { threw = true; }
  Require(threw, "zero bias tau rejected");
  threw = false;
  try {
    drone::MemsImuNoise noise(ZeroConfig());
    const double in[3] = {0, 0, 0};
    double go[3], ao[3];
    noise.Apply(in, in, 0, go, ao);
  } catch (const std::invalid_argument&) { threw = true; }
  Require(threw, "zero sample interval rejected");
}
}  // namespace

int main() {
  try {
    TestDisabled();
    TestZeroError();
    TestDeterministicSeed();
    TestWhiteNoiseDensity();
    TestTurnOnBiasAndScale();
    TestBiasInstability();
    TestQuantizationAndSaturation();
    TestInvalidConfig();
    std::puts("PASS MEMS IMU noise model");
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL: %s\n", e.what());
    return 1;
  }
}
