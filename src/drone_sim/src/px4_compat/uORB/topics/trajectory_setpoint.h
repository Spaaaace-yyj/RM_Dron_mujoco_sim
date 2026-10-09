#pragma once
#include <cstdint>
// Standalone storage adapters, not a uORB implementation.
struct trajectory_setpoint_s { uint64_t timestamp{}; float position[3]{}; float velocity[3]{}; float acceleration[3]{}; float jerk[3]{}; float yaw{}; float yawspeed{}; };
