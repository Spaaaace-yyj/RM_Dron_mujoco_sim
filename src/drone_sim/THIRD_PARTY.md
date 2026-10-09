# 第三方源码与修改

MuJoCo simulate 源码：google-deepmind/mujoco，Git tag 3.3.7。
https://github.com/google-deepmind/mujoco/tree/3.3.7/simulate
Apache License 2.0，版权声明保留于每个文件头部，许可证见 MUJOCO_LICENSE。

src/main.cc 派生自官方 main.cc，增加控制回调、ROS2 生命周期、模型加载和物理步后的传感器 hooks。
third_party/simulate/simulate.cc 增加 Drone UI、控制事件、ROS 模式状态同步、单步传感器 hook 和主线程相机渲染 hook。
其他 simulate 源文件保持上游内容。原始 main.cc 也保留于 third_party/simulate 供比较。

lodepng：lvandeve/lodepng，commit b4ed2cd7ecf61d29076169b49199371456d4f90b。
https://github.com/lvandeve/lodepng
其 zlib-style 许可证及版权声明包含在 lodepng.h / lodepng.cpp 中，文件未修改。

本项目自行新增的代码同样使用 Apache License 2.0。MuJoCo 动态库和 GLFW 不随压缩包分发，运行依赖用户安装的软件。

## PX4 控制算法（此次增加）

PX4/PX4-Autopilot，tag v1.14.3：
https://github.com/PX4/PX4-Autopilot/tree/v1.14.3

third_party/px4/src 中包含 PositionControl、ControlMath、AttitudeControl、RateControl、matrix 和 mathlib 的原始文件，未改动算法内容。PX4 许可证在 third_party/px4/LICENSE，各文件的版权和许可声明保持原样（包括数学库各自的许可）。

src/px4_compat 中的消息存储结构、geo 常量和平台宏是本项目为独立编译提供的适配层，不实现飞控系统服务。控制器输入/输出适配、姿态自稳 RC 目标生成、简化模式状态机和混控器属于本项目，不是完整 PX4 模块。所有增益已针对示例模型的物理推力/力矩尺度调整。

ROS2 接口编译验证使用 PX4/px4_msgs 的 release/1.14 原始消息定义；该消息包不随项目分发，用户通过现有 ROS2 工作区或克隆官方包提供。
