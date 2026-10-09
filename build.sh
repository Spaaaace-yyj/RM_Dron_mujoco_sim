colcon build --packages-up-to drone_sim --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCONDA_PYTHON=/home/spaaaaace/anaconda3/envs/mujoco/bin/python \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3  \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON