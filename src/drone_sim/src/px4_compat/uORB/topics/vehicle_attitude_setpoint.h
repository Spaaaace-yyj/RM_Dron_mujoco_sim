#pragma once
struct vehicle_attitude_setpoint_s { float roll_body{}, pitch_body{}, yaw_body{}, yaw_sp_move_rate{}; float q_d[4]{1,0,0,0}; float thrust_body[3]{}; };
