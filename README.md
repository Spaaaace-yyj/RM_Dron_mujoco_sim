# MuJoCo + PX4 控制算法 + ROS2 Humble 四旋翼仿真

MuJoCo 3.3.7，Ubuntu 22.04，C++17。独立项目，复用官方 simulate 常规 UI，直接链接 Conda 中 pip 安装的 MuJoCo 动态库。

## 功能与范围

- PX4 **v1.14.3 原始算法类**：PositionControl（位置/速度）、AttitudeControl（四元数姿态）、RateControl（角速度 PID），连同 ControlMath 和 matrix 库已打包。
- HOLD、遥控自稳 RC、ROS2 OFFBOARD 三种模式；解锁/上锁；输入超时退回 HOLD。
- PX4 风格 `px4_msgs` 输入和 SensorCombined/姿态/位置/状态/命令应答输出。
- Jumper T14 USB Joystick → ROS `/joy` → 姿态、偏航、手动油门。
- 30×30 米障碍场景：箱体、墙、柱体和视觉标记。
- 一组同步双目、一个独立单目、下视 8×8 ToF、原有 IMU；CameraInfo 和刚性外参静态 TF。
- 默认前视双目 + 下视单目，可通过 YAML 换为下视双目 + 前视单目；ToF 输出射线距离、有效图与有序点云。
- `/clock` 统一仿真时间。

**这是嵌入 PX4 控制算法的仿真器，不是完整 PX4 SITL。**状态来自 MuJoCo 真值，不运行 PX4 EKF、Commander、uORB 调度、参数服务、MAVLink、飞控故障检测或完整控制分配模块。ROS2 暴露的是明确列出的兼容接口子集，不能据此验证完整 PX4 的行为。

## 三相机与 ToF（2026-12-16）

传感器话题不绑定安装方向。默认 60 mm 前视双目、下视单目和下视 ToF；外参经 `/tf_static` 发布，支持刚性子支架。完整话题、布局切换和检查方法见 [传感器接口](src/drone_sim/docs/SENSOR_RIG.md)。

## 1. 环境与编译

你已安装 ROS2 Humble 和 Conda MuJoCo 3.3.7。ROS2 编译/运行用系统 Python，Conda Python 只用来定位 MuJoCo：

```bash
# 如当前正在 Conda 中，先退出它
conda deactivate
source /opt/ros/humble/setup.bash
sudo apt install build-essential cmake libglfw3-dev \
  python3-colcon-common-extensions ros-humble-joy \
  ros-humble-tf2-ros ros-humble-sensor-msgs ros-humble-nav-msgs \
  ros-humble-rosgraph-msgs ros-humble-std-srvs

mkdir -p ~/Code/drone_ros2_ws/src
cd ~/Code/drone_ros2_ws/src
# 把压缩包中的 drone_sim 文件夹放到这里
# 若已有同版本 px4_msgs，可复用已有安装，无需重复克隆
git clone --depth 1 --branch release/1.14 \
  https://github.com/PX4/px4_msgs.git

cd ~/Code/drone_ros2_ws
colcon build --packages-up-to drone_sim --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCONDA_PYTHON=/home/spaaaaace/anaconda3/envs/mujoco/bin/python \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch drone_sim sim.launch.py
```

`px4_msgs` 要使用 **release/1.14**，不要直接使用 main。消息定义须匹配；本项目不需要 MicroXRCEAgent，也不要让真实飞控在同一个 ROS_DOMAIN_ID 发布相同 /fmu 话题。

启动参数：

```bash
ros2 launch drone_sim sim.launch.py joy:=false
ros2 launch drone_sim sim.launch.py joy_device:=1
ros2 launch drone_sim sim.launch.py config:=/绝对路径/my_sim.yaml
ros2 launch drone_sim sim.launch.py scene:=/绝对路径/scene.xml
ros2 launch drone_sim sim.launch.py sensors:=$(ros2 pkg prefix --share drone_sim)/config/sensors_down_stereo.yaml
```

普通 CMake 也可：先 source ROS 和 px4_msgs 的安装环境，再 `cmake -S . -B build -DCONDA_PYTHON=...`。不使用 ROS2 时传 `-DENABLE_ROS2=OFF`；只测核心传 `-DBUILD_VIEWER=OFF -DENABLE_ROS2=OFF`。新版请使用新的构建目录，不复用之前 CLion 的 CMake 缓存。压缩包源码时间戳已统一设为过去的时间，避免未来时间戳造成 Ninja 重复生成。

CLion 需要继承 ROS 环境（在 source 完成的终端启动 CLion），并配置 CONDA_PYTHON。Program arguments 设 `scenes/arena.xml --ros-args --params-file config/sim.yaml`，Working directory 为项目根目录。安装后的程序已设置 MuJoCo 库 RPATH。

## 2. 界面与飞行模式

启动默认 **未解锁，HOLD**，机体会落到地面。右侧 Drone 面板：

- Control source：HOLD / RC / OFFBOARD。RC 需要有效 Joy；OFFBOARD 需要心跳和目标。
- Armed：解锁/上锁。RC 解锁要求油门低于 10%。
- Target XYZ：只用于 HOLD，采用 ENU 世界坐标，默认 `(0,0,1)` 米。HOLD 解锁后会起飞到该目标。

Space 暂停/继续，Backspace 重置，右方向键单步，F1 帮助，F4 传感器图表，左键旋转、右键平移、滚轮缩放。双击机体后 Ctrl 拖动施加扰动。

右侧另有 **Sensor failures** 面板，用于测试算法在画面被遮挡/无特征和 ToF 失效时的稳定性：

- **Stereo left / Stereo right / Mono**：`Normal` / `White` / `Black`。选择 `White` 或 `Black` 后，对应相机的所有图像话题仍按原频率、时间戳、尺寸和 frame 发布，但灰度/彩色图像变为全白或全黑；左目兼容调试深度变为全 `+Inf`；`CameraInfo` 不变。
- **ToF invalid**：ToF 的 `range` 和 `points` 变为全 `NaN`，`valid` 变为全 `0`，与超量程/无返回的表示一致；ToF `CameraInfo` 仍按原频率发布。
- IMU 不提供失效开关。该面板只替换发布的传感器数据和对应按需生成的图像，不改变物理仿真、控制器或渲染出的三维场景；失效状态会一直保持到再次修改，重置模型后仍保留。

重置/时间回退会清除控制积分、输入新鲜度并上锁。需要重新解锁；外部脚本若仍在发送解锁指令，可能在心跳重新建立后再次解锁。

失去 `/joy` 0.5 秒或 Offboard 心跳/目标 0.5 秒后，切换到 HOLD 并捕获当前位置作为悬停目标。此行为是本项目的简化规则，不对应完整 PX4 failsafe 参数体系。暂停时外部心跳应继续发送；超时以本机 steady clock 判定，恢复后会检查输入是否仍有效。

## 3. Jumper T14

把 T14 通过支持数据的 USB 线连接电脑，在遥控器上选择 USB Joystick（具体菜单取决于遥控器固件）。不需要接收机。

```bash
source ~/Code/drone_ros2_ws/install/setup.bash
ros2 run joy joy_enumerate_devices
# launch 默认已经启动 joy_node，不要再开第二个
ros2 topic echo /joy
```

分别移动每个摇杆，确认 axes 数组的下标与方向。编辑 `config/sim.yaml`，再重新启动：

| 参数 | 意义/初始假设 |
|---|---|
| joy.axis.roll / pitch / yaw / throttle | 0 / 1 / 3 / 2，仅为起始映射 |
| joy.sign.* | 调整正负方向 |
| joy.arm_button | -1 禁用，配置后上升沿切换解锁 |
| joy.mode_button | -1 禁用，配置后上升沿切换 RC/OFFBOARD |

按钮默认禁用，先用 UI 或服务切换，确认真实按钮后再启用。joy_node 发布频率设为 50 Hz，没移动摇杆时也会持续发布。默认 joy_device 为 SDL 设备序号 0，不一定等于 `/dev/input/js0`。

归一化 RC 输入：roll 正值右倾、pitch 正值前倾、yaw 正值左转；油门由映射后的轴 `[-1,+1]` 转为 `[0,1]`。调节 sign 使最低油门为 0，不能把一个回中轴误认作油门。

RC 是姿态自稳 + **手动油门**，不保持高度；最大倾角约 0.5 rad，偏航角速度约 1.5 rad/s。此示例机体水平悬停油门约 41%，不代表你的真实飞机。

```bash
ros2 service call /drone_sim/mode_rc std_srvs/srv/Trigger '{}'
ros2 service call /drone_sim/arm std_srvs/srv/Trigger '{}'
ros2 service call /drone_sim/disarm std_srvs/srv/Trigger '{}'
ros2 service call /drone_sim/mode_hold std_srvs/srv/Trigger '{}'
```

## 4. ROS2 控制（Offboard）

| 输入话题 | 类型 | 支持范围 |
|---|---|---|
| /fmu/in/offboard_control_mode | px4_msgs/OffboardControlMode | position、velocity、acceleration |
| /fmu/in/trajectory_setpoint | px4_msgs/TrajectorySetpoint | NED 位置/速度/加速度、yaw/yawspeed；NaN 表示未设置 |
| /fmu/in/vehicle_command | px4_msgs/VehicleCommand | 解锁/上锁、模式切换 |
| /joy | sensor_msgs/Joy | USB 遥控器输入 |

进入 OFFBOARD 前要连续发送心跳至少 1 秒，且心跳和目标都未超过 0.5 秒。建议 20 Hz 同时发送二者。不同于完整 PX4 对 position setpoint 可只发一次，本项目要求 setpoint 持续更新。只支持位置/速度/加速度链，不支持 attitude/body_rate/actuator Offboard。

VEHICLE_CMD_DO_SET_MODE：param1=1，param2=6 是 OFFBOARD，3 是 HOLD（POSCTL），7 是 RC（STAB）。VEHICLE_CMD_COMPONENT_ARM_DISARM：param1=1 解锁，0 上锁。目标系统/组件为 1（0 广播也接受）。其他命令返回 UNSUPPORTED。

模式切换与解锁结果可读取 `/fmu/out/vehicle_command_ack` 和 `/fmu/out/vehicle_status`。不能进入 Offboard 时查看心跳、NaN/有限目标和消息版本。模式切换不会自动解锁。

运行附带的例子（会在心跳建立后请求 OFFBOARD 并解锁）：

```bash
ros2 run drone_sim offboard_demo.py
# 例如向北 2 米、向东 1 米、高度 2 米
ros2 run drone_sim offboard_demo.py --ros-args \
  -p north:=2.0 -p east:=1.0 -p altitude:=2.0
```

停止脚本后退回 HOLD，而不是自动上锁/自由落体。示例使用 steady-clock 定时器保证暂停时仍发送心跳，消息 timestamp 使用 /clock 仿真时间。

## 5. 传感器、坐标和时间

| 输出 | 类型/坐标 | 默认频率 |
|---|---|---|
| /fmu/out/sensor_combined | px4_msgs/SensorCombined，FRD | 500 Hz |
| /fmu/out/vehicle_attitude | px4_msgs/VehicleAttitude，NED/FRD 四元数 | 50 Hz |
| /fmu/out/vehicle_local_position | px4_msgs/VehicleLocalPosition，NED 真值 | 50 Hz |
| /fmu/out/vehicle_status | px4_msgs/VehicleStatus，简化模式/解锁状态 | 50 Hz |
| /imu/data | sensor_msgs/Imu，imu_link | 500 Hz |
| /sensors/stereo/left/image_raw、right/image_raw | sensor_msgs/Image，mono8，同步双目 | 请求 30 Hz |
| /sensors/mono/image_raw | sensor_msgs/Image，mono8，独立单目 | 请求 30 Hz |
| /sensors/tof/range、valid | 8×8 Image，32FC1 米制射线距离 / mono8 有效图 | 15 Hz |
| /sensors/tof/points | PointCloud2，8×8，tof_optical_frame | 15 Hz |
| /camera/rgb/image_raw（左目兼容别名） | sensor_msgs/Image，rgb8 | 随左目 |
| /camera/gray/image_raw（左目兼容别名） | sensor_msgs/Image，mono8 | 随左目 |
| /camera/depth/image_raw（左目调试深度） | sensor_msgs/Image，32FC1，光轴深度，米 | 随左目 |
| /camera/camera_info | sensor_msgs/CameraInfo | 与图像一致 |
| /ground_truth/odometry | nav_msgs/Odometry，map / base_link | 50 Hz |
| /clock、/tf、/tf_static | 仿真时间、动态与静态 TF | 随物理状态 |

世界 map：ENU（X 东，Y 北，Z 上）；base_link：FLU（X 前，Y 左，Z 上）。PX4 接口：NED 世界、FRD 机体。换算：`NED=(ENU_y, ENU_x, -ENU_z)`，`FRD=(FLU_x, -FLU_y, -FLU_z)`。初始朝向世界 +X，对应 NED yaw=π/2，不是零。

所有图像 Header stamp、IMU Header stamp、TF、/clock 和 px4 timestamp 对齐仿真时间；px4 timestamp 单位微秒，不是墙钟纪元。ROS 下游节点开启 `use_sim_time=true`。无需再做 PX4 boot-time 到系统时间的 offset 转换。

IMU gyro/accel 按采样区间累积平均，SensorCombined 的 integral_dt 为实际区间微秒。频率不能超过物理 500 Hz；不能整除时按时间截止点交替采样。默认带可配置 MEMS 误差模型（`imu.noise.*`）：白噪声密度、上电偏置、Gauss-Markov 偏置不稳定性、比例因子误差、量化与饱和。噪声只进入发布的 `/imu/data` 与 `/fmu/out/sensor_combined`，控制仍使用 MuJoCo 真值；`imu.noise.enabled: false` 可恢复理想 IMU。噪声密度为连续时间单位（每 √Hz），与 `imu.hz` 无关；`seed: 0` 每次重置随机，固定 seed 可复现。加速度计测的是机体系比力（`a - g`），不是世界系运动学加速度：真实 MEMS IMU 同样只测自身敏感轴上的比力，没有世界系概念（静止时读约 +9.81 的重力反作用，自由落体时读 0）。机体模型没有气动阻力，无外力时推力沿机体 Z，因此即使水平机动，原始机体系 X/Y 也接近 0（只剩噪声）；这不代表世界系加速度为 0，需结合姿态换算。静止时 FLU Z 约 +9.81、FRD Z 约 -9.81。VINS 的 IMU 预积分正是使用“机体系比力 + 陀螺姿态 + 扣重力”，因此 `/imu/data` 保持机体系原始量即可，不要改成世界系加速度。sensor_msgs/Imu 不发布姿态估计，orientation_covariance[0]=-1。

深度是**相机光轴 Z 方向距离**，不是欧氏射线长度；无返回为 +Inf。RGB、灰度、深度同视角同时间戳且已上下翻转为 ROS 图像方向。针孔相机无畸变，不模拟曝光、卷帘或 RealSense IR。相机由独立 EGL 渲染线程按仿真时间离屏渲染，不依赖 viewer 窗口是否可见或被遮挡；实际帧率仍受 GPU 和仿真速度限制。`drone_headless` 核心测试不发布图像。

外参通过 `/tf_static` 从 `base_link` 发布到 `imu_link`、`stereo_left_optical_frame`、`stereo_right_optical_frame`、`mono_optical_frame`、`tof_optical_frame`。YAML 位置单位米，四元数为 ROS xyzw，表示 optical 到 FLU 的旋转。支持刚性多级子 body，不支持带活动关节的传感器支架。

真值动态 TF 默认关闭，`ground_truth.publish_tf=true` 时只发布 `map → ground_truth_base_link`，避免与估计器抢占 `base_link`。IMU 和双目/单目间外参可以直接查询静态 TF。

原 `/camera/*` 是双目左相机的兼容别名，`camera_optical_frame` 是左 optical frame 的恒等子 frame。算法输入建议使用 `/sensors/*`；原 `/camera/depth/image_raw` 是调试真值深度，不作为 RAVIRO 输入。

查看：

```bash
ros2 topic hz /fmu/out/sensor_combined
ros2 topic hz /camera/gray/image_raw
ros2 run tf2_ros tf2_echo imu_link camera_optical_frame
ros2 topic echo /fmu/out/vehicle_status
```

传感器使用 best-effort QoS，RViz Image 订阅要选 Best Effort。TF static 使用可靠、transient-local。

## 6. 结构和算法

- `src/drone_controller.cpp`：PX4 算法适配、ENU/NED、FLU/FRD 换算、模式与输入新鲜度、四旋翼分配。
- `third_party/px4/`：PX4 v1.14.3 原始控制算法与数学库。
- `src/px4_compat/`：独立编译用的最小存储结构/平台宏，没有伪装实现 uORB。
- `src/ros_bridge.cpp`：ROS 消息、服务、遥控映射、TF、传感器时间。
- `src/camera_renderer.cpp`：相机离屏渲染、灰度和深度换算。
- `src/imu_noise.cpp`：MEMS IMU 白噪声、偏置、比例因子、量化与饱和模型。
- `src/main.cc`、`third_party/simulate/`：完整官方 viewer；增加模式/解锁面板与生命周期、传感器 hooks。
- `scenes/arena.xml`：大场景；`scenes/drone.xml` 保留小场景。
- `scripts/offboard_demo.py`：持续心跳/目标和请求模式、解锁的例子。

模型仍是示例：1 kg，惯量 0.006/0.006/0.010 kg·m²，旋翼位置 (±0.12,±0.12,0) 米，单旋翼 0–6 N。ctrl 单位牛顿。PX4 位置输出归一化推力按最大总推力转换；角速度 PID 增益按本模型的 N·m 输出尺度调节。分配器是本项目的解析 X 型混控，包含逐电机限幅和积分饱和反馈，不是完整 PX4 Control Allocation。

没有电机延迟、真实桨叶气动/风场/地面效应和碰撞后状态机；机体无气动阻力，IMU 只有 MEMS 误差模型。障碍物有真实碰撞，但没有自动避障规划；需要你在 ROS2 中接入感知/规划。不能把这些增益直接当成真实飞控参数。

控制只在仿真时间前进时积分；paused mj_forward 不重复积分。ROS 回调不读写 mjData，传感器和渲染使用官方仿真互斥锁。

## 7. 测试

```bash
# 普通 CMake 测试
ctest --test-dir build --output-on-failure
# colcon
colcon test --packages-select drone_sim
colcon test-result --verbose
# 启动仿真后做实际 ROS2 检查（会请求 Offboard、解锁并飞行）
python3 tests/ros_smoke.py
```

可选同进程 EGL 测试（需要 EGL/OpenGL，使用 Conda 中的 MuJoCo Python）：构建时加入 `-DBUILD_ROS_TEST_RUNNER=ON`，在 source ROS2 和 px4_msgs 后运行：

```bash
/home/spaaaaace/anaconda3/envs/mujoco/bin/python tests/run_egl_integration.py \
  /绝对路径/build/libros_integration_runner.so
```

这项测试验证消息负载、RC 高油门解锁门限、RC/Offboard 模式、命令应答和超时回 HOLD；它使用 ROS2 同进程通信，跨进程 DDS 和 TF 接收仍需 `ros_smoke.py` 验证。

详见 TEST_RESULTS.txt。真实 T14 的轴/按钮与 Ubuntu 桌面 UI 需要在你的电脑上确认；设备映射不能预先假设。

许可证与上游来源见 LICENSE、MUJOCO_LICENSE、THIRD_PARTY.md。
