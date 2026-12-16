#!/usr/bin/env python3
"""Render the actual C++ camera rig using EGL; no ROS or window is required."""
import ctypes
import sys

try:
    from mujoco.egl import GLContext
    context = GLContext(320, 240)
    context.make_current()
except Exception as exc:
    print(f'SKIP: EGL unavailable: {exc}')
    raise SystemExit(77)
try:
    library = ctypes.CDLL(sys.argv[1])
    library.rig_render_probe.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_double)]
    library.rig_render_probe.restype = ctypes.c_int
    result = (ctypes.c_double * 3)()
    code = library.rig_render_probe(sys.argv[2].encode(), result)
    if not code:
        print(f'PASS actual stereo disparity={result[0]:.4f} px expected={result[1]:.4f}; down Z={result[2]:.4f} m; swapped layout and nested mounts')
finally:
    context.free()
raise SystemExit(code)
