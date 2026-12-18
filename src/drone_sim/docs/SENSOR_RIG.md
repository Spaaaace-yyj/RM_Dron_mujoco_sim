# 三相机与 8×8 ToF 仿真接口

固定传感器组成：一组常规双目、一个独立单目、一个多区 ToF、原有 IMU。
话题和 frame 按传感器角色命名，不绑定“前/下”方向。

## 启动与安装布局

默认前视双目、下视单目、下视 ToF，双目基线 60 mm：

```bash
source install/setup.bash
ros2 launch drone_sim sim.launch.py joy:=false
```

切换为下视双目、前视单目、下视 ToF：

```bash
ros2 launch drone_sim sim.launch.py joy:=false \
  sensors:=$(ros2 pkg prefix --share drone_sim)/config/sensors_down_stereo.yaml
```

`config` 是原有控制/通用配置；`sensors` 是后加载的传感器配置文件。
自定义安装只需复制一个布局 YAML 并修改位置、四元数和视场，再通过 `sensors:=/absolute/path/rig.yaml` 启动。
这些配置在模型加载时真实修改相机和 ToF site 的位置、姿态，不只是改 TF。
参数在启动时读取，不支持运行中通过 `ros2 param set` 改安装位置。

使用普通 CMake/CLion 直接运行时，传两个参数文件：

```bash
drone_sim /absolute/path/scenes/arena.xml --ros-args \
  --params-file /absolute/path/config/sim.yaml \
  --params-file /absolute/path/config/sensors_front_stereo.yaml
```

## 图像与标定

| 角色 | 灰度图（mono8） | 彩色图（rgb8） | CameraInfo | optical frame |
|---|---|---|---|---|
| 双目左 | `/sensors/stereo/left/image_raw` | `/sensors/stereo/left/image_color` | `/sensors/stereo/left/camera_info` | `stereo_left_optical_frame` |
| 双目右 | `/sensors/stereo/right/image_raw` | `/sensors/stereo/right/image_color` | `/sensors/stereo/right/camera_info` | `stereo_right_optical_frame` |
| 独立单目 | `/sensors/mono/image_raw` | `/sensors/mono/image_color` | `/sensors/mono/camera_info` | `mono_optical_frame` |

默认三路均 640×480、请求 30 Hz。`camera.stereo_fps`、`camera.mono_fps` 分别设置双目组和独立单目的采样频率。
双目在同一次传感器渲染调用中使用同一份锁定物理状态，左右图像、CameraInfo 的采集时间戳完全相同。
独立单目单独调度，不等待它才能发布双目。每个相机可通过 `rig.stereo.left.enabled`、`rig.stereo.right.enabled`、`rig.mono.enabled` 在启动时单独停用。

所有相机都是理想全局快门针孔模型，无畸变。双目左右必须具有相同姿态、视场和内参，右相机相对左相机位于左 optical +X 方向；配置不满足时会拒绝启动。
这使默认双目已经满足理想极线对齐，CameraInfo 的 `R=I`，右目 `P[3]=-fx*baseline`。安装方向可以整体旋转，不能任意把两只相机朝向不同方向后仍视作这组常规双目。

图像时间戳是当前物理状态采样时间；本轮没有曝光积分、滚动快门或传输延迟模型。
调度跨过未执行的截止点时只采当前帧，不伪造中间帧。相机由独立 EGL 渲染线程按仿真时间生成，不受 viewer 窗口遮挡/最小化/刷新节流影响；实际帧率仍受 GPU 和仿真速度限制，应使用 `ros2 topic hz` 和时间戳检查实测值。

## ToF 数据

| 话题 | 类型 | 定义 |
|---|---|---|
| `/sensors/tof/range` | `sensor_msgs/Image`，32FC1 | 默认 8×8，各区域中心射线的欧氏距离，米；无效为 NaN |
| `/sensors/tof/valid` | `sensor_msgs/Image`，mono8 | 255 有效、0 无效；不是信号强度或真实置信度 |
| `/sensors/tof/camera_info` | `sensor_msgs/CameraInfo` | 各区域中心射线的等效针孔方向参数 |
| `/sensors/tof/points` | `sensor_msgs/PointCloud2` | 8×8 有序点云；float32 字段 x/y/z/range；无效项全为 NaN |

四种表示共用采样时间和 `tof_optical_frame`。它们来自同一组观测，算法不能将 range、点云和由它们拟合的平面重复当作独立信息融合。

默认水平/垂直视场各 45°、15 Hz、量程 0.05–4 m。可配置 `tof.rows`、`tof.cols`、`tof.hz`、`tof.fov_x_deg`、`tof.fov_y_deg`、`tof.min_range`、`tof.max_range`。
ToF 在物理更新中采样，不依赖相机渲染和 `camera.enabled`。

区域按图像行优先排列：列增加沿 optical +X，行增加沿 optical +Y，+Z 为传感器朝向。
令区域像素为 `(u,v)`，使用 ToF CameraInfo 的 `K`：

```text
r = normalize([(u-cx)/fx, (v-cy)/fy, 1])
point = range * r
```

range 是射线长度，不是 point.z。近于最小量程的第一个返回会失效，不能越过近处物体读后面的表面。
整架机器人及其子 body 不作为返回；默认也排除 `contype=conaffinity=0` 的可视化几何，避免目标指示球等调试物体污染测距。
可用 `tof.include_visual_geoms=true` 将这些非机器人、非碰撞的可视几何也纳入测距。
支持 MuJoCo 基本几何、mesh 和 heightfield；不支持 SDF，遇到相关场景会明确报错。

这是理想中心射线测距，不模拟真实模块的积分时间、区域内多目标、串扰、反射率、太阳光、噪声或多径。
后续与真实型号对齐时将增加独立的传感器误差模型。

## 外参和真值隔离

传感器刚性外参通过可靠、transient-local 的 `/tf_static` 一次发布，晚加入的算法节点也可读取。

| parent | child |
|---|---|
| `base_link`（FLU） | `imu_link` |
| `base_link` | `stereo_left_optical_frame` |
| `base_link` | `stereo_right_optical_frame` |
| `base_link` | `mono_optical_frame` |
| `base_link` | `tof_optical_frame` |

YAML 中的 `position` 是传感器原点在 base_link 中的位置，单位米；`quaternion_xyzw` 是把传感器 optical 坐标旋转到 base_link 的 ROS 四元数 `[x,y,z,w]`。
optical 坐标均为 X 右、Y 下、Z 前。IMU 保持原生 site 坐标，不为了图像布局改变 IMU 安装。

外参使用实际加载后的 MuJoCo 位姿计算，支持在机器人下的刚性多级支架。带可动关节的相机/ToF 支架会被拒绝；不能把动态外参发布为静态 TF。
算法可查询 `imu_link → 各 optical frame` 得到 IMU—传感器外参，不需要读 MuJoCo 真值位置。

```bash
ros2 run tf2_ros tf2_echo imu_link stereo_left_optical_frame
ros2 run tf2_ros tf2_echo stereo_left_optical_frame stereo_right_optical_frame
ros2 run tf2_ros tf2_echo imu_link tof_optical_frame
```

`ground_truth.publish_tf` 默认 false。开启时真值 TF 使用 `map → ground_truth_base_link`，不会抢占未来估计器的 `odom/map → base_link`。
真值 `/ground_truth/odometry`、PX4 兼容接口中的真值姿态/位置仍用于评估和现有控制；传感器改造没有把飞行控制反馈切换成估计值。
RAVIRO 输入应仅使用上述原始灰度图、CameraInfo、ToF、IMU 和静态外参；不订阅真值里程计、真值动态 TF 或调试深度。
尚未运行里程计时，可在 RViz 使用 `base_link` 作为 Fixed Frame 查看 ToF 和外参。

为兼容原节点，默认 `/camera/rgb/image_raw`、`/camera/gray/image_raw`、`/camera/camera_info` 是**双目左相机**的别名，`camera_optical_frame` 是左 optical frame 的恒等子 frame。
`/camera/depth/image_raw` 是该左目的理想光轴深度调试输出。改变布局时这些别名随左相机改变，不保证一直朝前。
可以用 `camera.publish_legacy_topics=false` 关闭整组别名；`camera.publish_depth=false` 单独关闭调试深度。

## IMU 噪声与误差模型

`/imu/data`（`imu_link`，FLU）和 `/fmu/out/sensor_combined`（FRD）默认注入同一组可配置 MEMS 误差，参数为 `imu.noise.*`：

| 参数 | 默认 | 含义 |
|---|---|---|
| `imu.noise.enabled` | true | false 时恢复理想 IMU |
| `imu.noise.seed` | 0 | 0 为每次重置随机；固定值可复现 |
| `imu.noise.gyro_noise_density` | 2.4e-4 | 陀螺白噪声密度，rad/s/√Hz |
| `imu.noise.accel_noise_density` | 1.72e-3 | 加计白噪声密度，m/s²/√Hz |
| `imu.noise.*_turn_on_bias_std` | 2e-3 / 5e-2 | 每次重置的上电偏置标准差 |
| `imu.noise.*_bias_instability` | 2e-4 / 1e-2 | 运行中偏置不稳定性（Gauss-Markov 稳态标准差） |
| `imu.noise.*_bias_tau` | 60 | 偏置不稳定性相关时间，秒 |
| `imu.noise.*_scale_error` | 2e-3 | 比例因子相对误差标准差 |
| `imu.noise.*_quantization` | 1e-3 / 5e-3 | 每 LSB 分辨率，0 关闭量化 |
| `imu.noise.*_range` | 34.9 / 157 | 饱和限幅，≤0 关闭 |

白噪声按连续时间密度实现，单样本标准差为 `density / sqrt(dt)`，因此改变 `imu.hz` 不会改变物理噪声水平；多个物理采样平均时，等效噪声也随之降低。偏置、比例因子和随机数在模型加载/时间回退时重置。默认值是 datasheet 量级的消费级 MEMS 示例，不对应某一只具体器件；算法应使用自己的 `acc_n/gyr_n` 等参数匹配，而不能假设两者自动一致。

IMU 噪声本身只进入发布的话题，控制器仍使用 MuJoCo 真值状态，因此不会改变悬停/轨迹跟踪结果。

加速度计输出是 IMU 机体系的比力（`a - g`），不是世界系运动学加速度。真实 MEMS IMU 也是如此：它只测量自身敏感轴上的比力，没有世界系概念，也不知道自己的朝向；水平静止时读约 `+9.81` 的重力反作用，自由落体时读 `0`，而世界系运动加速度分别是 `0` 和向下的 `g`。当前机体模型没有气动阻力，无外力时推力沿机体 Z，因此即使水平机动，原始机体系 `X/Y` 也接近 0（只剩噪声）；这不代表世界系加速度为 0。要得到世界系加速度，必须结合姿态估计：`a_world = R_world_body * a_measured + g_world`。`/imu/data` 与 SensorCombined 来自同一样本，区别仅是 FLU/FRD 符号与轴约定。

某些飞控/组合导航模块会输出“世界系加速度估计”（例如 PX4 EKF 的 NED 加速度），但那是传感器融合后的状态估计，依赖姿态/重力估计与时间同步，不是原始 IMU 测量；VINS 预积分使用的是原始机体系 IMU。

## 作为 VINS 输入

VINS-Mono 一类算法对加速度计的使用方式正是把机体系比力旋转到世界系再处理，例如其 `processIMU` 中：

```text
un_acc = R_world_imu * (a_meas - b_a) - g_vins
```

这里 `g_vins = (0, 0, +9.81)`、世界 Z 向上；它与本项目的 ENU 公式 `a_world = R_world_imu * a_meas + g_world`（`g_world = (0, 0, -9.81)`）等价。因此 `/imu/data` 应保持机体系比力，不要再预先转成世界系加速度，否则 VINS 会重复旋转和扣重力。

VINS 的姿态来自陀螺积分，因此陀螺噪声、偏置和 IMU—相机时间同步仍然需要单独检查。当前默认噪声在 500 Hz 下发布的样本标准差约为加计 0.038 m/s²、陀螺 0.0054 rad/s，可与 VINS 配置中的 `acc_n`/`gyr_n` 对照调整（该版本 VINS 源码把二者作为每个 IMU 样本的离散噪声使用）。

机体系 `X/Y` 在无气动阻力、无外力时接近 0 是正常的，包括水平机动；因为推力沿机体 Z，原始加计的水平轴只反映非重力的水平作用力。VINS 仍可通过姿态把机体系 Z 比力转换到世界系，恢复真实水平加速度。

## 传感器失效注入

viewer 右侧的 **Sensor failures** 面板用于制造“画面遮挡/无特征”和 ToF 无返回场景：

| 控件 | 选项 | 输出行为 |
|---|---|---|
| Stereo left / Stereo right / Mono | Normal / White / Black | `White`：该相机灰度、彩色图像全 255；`Black`：全 0。图像话题、时间戳、尺寸、`frame_id` 和 `CameraInfo` 保持不变 |
| 左目兼容深度 | 随左目失效 | `/camera/depth/image_raw` 全为 `+Inf` |
| ToF invalid | 勾选 | `/sensors/tof/range` 和 `/sensors/tof/points` 全 `NaN`，`/sensors/tof/valid` 全 `0`；与超量程/无返回表示一致 |

失效面板不改变物理、控制器、三维场景渲染或图像话题频率；相机失效时仍执行渲染并替换输出负载，ToF 失效时仍生成相同尺寸/内参的 ToF 帧。相机或 ToF 在 `camera.enabled=false` / 单相机 `rig.*.enabled=false` / `tof.enabled=false` 时不发布，也就没有失效输出。IMU 没有失效控制。失效状态保存在进程内，模型重置后继续有效。

## 验证

启动仿真后，在 source 相同 ROS 工作空间的另一个终端运行只读检查，不会解锁：

```bash
ros2 run drone_sim check_sensor_rig.py
ros2 topic hz /sensors/stereo/left/image_raw
ros2 topic hz /sensors/mono/image_raw
ros2 topic hz /sensors/tof/range
```

检查脚本验证三路图像、左右时间戳交集、右目投影与 TF 基线、ToF 图像和点云的一致性、射线方向、NaN 无效值，以及静态 TF。近地时 ToF 全无效是允许的数据状态，会报告实际有效区域数。

纯 C++/EGL 测试，无需 ROS：

```bash
cmake -S src/drone_sim -B build/sensors -DBUILD_VIEWER=OFF -DENABLE_ROS2=OFF \
  -DCONDA_PYTHON=/path/to/python_with_mujoco -DCMAKE_BUILD_TYPE=Release
cmake --build build/sensors -j4
ctest --test-dir build/sensors --output-on-failure
```

包含四张实际场景和带嵌套支架的测试场景，验证布局互换、量程、时间回退、配置错误、实际 EGL 双目视差，并回归原有飞行控制。
EGL 不可用时渲染项会标记跳过；不能把跳过算成渲染验证通过。

`.github/workflows/sensor-rig.yml` 在 Ubuntu 22.04 / ROS2 Humble 中构建真实消息、ROS bridge 和 viewer，并执行核心测试及真实 ROS2 消息集成测试。
历史验证记录与本轮实际验证范围见 `TEST_RESULTS.txt`。
