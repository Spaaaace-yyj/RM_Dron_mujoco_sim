# 明亮 VINS 测试地图（2026-10-09）

`arena.xml` 更新为 60×60 米场地，边界墙高 6 米。无人机质量、惯量、执行器和 IMU 保持原定义。2026-12-16 起采用可配置三相机 + ToF 布局；内参和外参以当前 CameraInfo 与静态 TF 为准。

新增内容：

- 明亮天空背景、增强头灯与 5 个柔和方向光，减少大片暗区。
- 8 张不同的程序生成纹理，包括深色直角、矩形和不对称二进制细节；纹理覆盖箱体、墙和隔板。
- 20 个不规则排列的箱体、10 根柱体、5 道隔墙、8 块独立特征板、3 个穿越门。
- 不同大小的地面标记和墙面凸起，提供多个深度层次的角点。
- 中央约 6×6 米的区域保留给起飞和初始控制测试。

## 使用已有项目

从新压缩包复制整个 `scenes/` 文件夹到你的项目中。必须同时复制 `scenes/textures/`，只复制 XML 会导致纹理文件找不到。

直接运行的 CLion 项目无需重新编译 C++，重新加载 `scenes/arena.xml` 即可。运行中的 viewer 可打开此 XML 或拖入 XML。

若通过 colcon 安装后运行，复制源码场景后执行：

```bash
colcon build --packages-select drone_sim
source install/setup.bash
ros2 launch drone_sim sim.launch.py
```

如果打开后仍是旧地图，确认 viewer/launch 读取的是你刚更新的文件，而不是旧的 install 副本。

原 30×30 米地图保留为 `arena_legacy.xml`；原小场景仍是 `drone.xml`。预览在项目的 `docs/map_preview/` 中。

这是为视觉特征提取设计的测试场景，纹理存在重复，不保证 VINS 一定初始化或稳定。估计仍取决于运动激励、图像/IMU 时间同步、实际帧率和跟踪参数。中央悬停不会自动提供充分的初始化运动。

碰撞启用在墙、箱体、柱体、隔板和门框上；薄地面标记及墙面小标记仅用于视觉。地图静态纹理 PNG 由本项目生成，无外部素材依赖。

## 从 Git 干净检出

8 张 PNG 已随源码跟踪，修复了旧仓库忽略 PNG 而缺少纹理的问题。可用 `python3 src/drone_sim/scripts/generate_scene_textures.py` 从项目根目录重现这些纹理，仅依赖 Python 标准库。
