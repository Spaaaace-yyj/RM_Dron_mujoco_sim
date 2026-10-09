#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <limits>
#include <cmath>

namespace drone
{
 enum class Mode { Hold = 0, RC = 1, Offboard = 2 };

 struct Setpoint
 {
  std::array<float, 3> position, velocity, acceleration;
  float yaw = std::numeric_limits<float>::quiet_NaN(), yaw_rate = 0;

  Setpoint()
  {
   position.fill(NAN);
   velocity.fill(NAN);
   acceleration.fill(NAN);
  }
 };

 struct Status
 {
  Mode mode;
  bool armed;
  bool offboard_ready;
  bool joy_valid;
 };

 void Control(const mjModel*, mjData*);
 void ModelLoaded(const mjModel*, mjData*);
 void SetTarget(double x, double y, double z);
 bool RequestMode(Mode);
 bool SetArmed(bool);
 Status GetStatus();
 void Heartbeat(bool position, bool velocity, bool acceleration, double wall_time);
 bool ReceiveSetpoint(const Setpoint&, double wall_time);
 void ReceiveJoy(double roll, double pitch, double yaw, double throttle, double wall_time);
 double WallTime();
 void SetClockForTests(double); // negative restores steady clock
}
