#!/usr/bin/env python3
"""Run the optional C++ ROS probe with a current MuJoCo EGL context.

Source ROS2/px4_msgs first. Use a Python with mujoco 3.3.7 installed.
No desktop UI or joystick hardware is used by this test.
"""
import argparse
import ctypes
from pathlib import Path
from mujoco.egl import GLContext

parser = argparse.ArgumentParser()
parser.add_argument('module', help='Absolute path to libros_integration_runner.so')
parser.add_argument('--scene', default=str(Path(__file__).resolve().parents[1] / 'scenes/arena.xml'))
parser.add_argument('--duration', type=float, default=14.0)
parser.add_argument('--sensors', help='Sensor ROS parameter YAML, also exercises real ROS2 parameter parsing')
args = parser.parse_args()
context = GLContext(640, 480)
context.make_current()
try:
    module = ctypes.CDLL(str(Path(args.module).resolve()))
    module.ros_test_run.argtypes = [ctypes.c_char_p, ctypes.c_double]
    module.ros_test_run.restype = ctypes.c_int
    if args.sensors:
        module.ros_test_run_with_params.argtypes = [ctypes.c_char_p, ctypes.c_double, ctypes.c_char_p]
        module.ros_test_run_with_params.restype = ctypes.c_int
        result = module.ros_test_run_with_params(str(Path(args.scene).resolve()).encode(), max(12.0, args.duration),
                                               str(Path(args.sensors).resolve()).encode())
    else:
        result = module.ros_test_run(str(Path(args.scene).resolve()).encode(), max(12.0, args.duration))
finally:
    context.free()
raise SystemExit(result)
