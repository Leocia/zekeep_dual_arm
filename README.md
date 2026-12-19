# Zekeep 双臂交接

Ubuntu 22.04（x86_64） · ROS 2 Humble · MoveIt 2 · MuJoCo 3.10.0

流程：视觉定位、左臂抓取、双臂交接、右臂放置、双臂复位。

## 1. 安装 MuJoCo 与编译依赖

在首次配置的电脑上执行。

```bash
sudo apt update
sudo apt install -y wget libglfw3-dev libeigen3-dev
wget -O /tmp/mujoco-3.10.0-linux-x86_64.tar.gz https://github.com/google-deepmind/mujoco/releases/download/3.10.0/mujoco-3.10.0-linux-x86_64.tar.gz
sudo mkdir -p /opt/mujoco
sudo tar -xzf /tmp/mujoco-3.10.0-linux-x86_64.tar.gz -C /opt/mujoco
```

## 2. 编译并运行

在本工程根目录打开终端。

```bash
source /opt/ros/humble/setup.bash
export MUJOCO_DIR=/opt/mujoco/mujoco-3.10.0
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch zekeep_dual_arm bringup_all.launch.py
```

每次在新终端运行前，执行 ROS 2 和本工程的 `source` 命令。按第 1 步统一安装的电脑直接使用上述 `MUJOCO_DIR`。同时只启动一个仿真实例。

MuJoCo 窗口支持鼠标拖动调整视角、滚轮缩放，按 Esc 退出仿真。

自动检测与执行在启动后完成，无需手动控制机械臂。

## 3. 核心代码

- [simulator.cpp](src/zekeep_dual_arm/src/simulator.cpp)：MuJoCo 仿真、ros2_control 位置接口、仿真时钟与 RGB-D 相机。
- [apple_detector.py](src/zekeep_dual_arm/launch/apple_detector.py)：深度分割、三维坐标计算与目标锁定。
- [pick_apple.py](src/zekeep_dual_arm/launch/pick_apple.py)：MoveIt 规划、夹爪控制、抓取、交接、放置及复位。
- [spawn_table_scene.py](src/zekeep_dual_arm/launch/spawn_table_scene.py)：桌面与临时保护区域的规划场景设置。
- [table_scene.xml](src/zekeep_dual_arm/model/table_scene.xml)：仿真场景。

交接及放置参数（单位 m）

| 参数 | 默认值 |
|---|---|
| `HANDOVER_POS` | (0.362, 0.020, 0.563) |
| `HANDOVER_OFFSET` | 0.055 |
| `PLACE_POS` | (0.35, -0.2, 0.44) |

夹爪闭合确认后才切换物体归属。物体在仿真中通过位置控制跟随末端，运动规划包含桌面及机械臂碰撞检查。

## 4. 验证

默认场景已完成自动视觉定位、左臂抓取、双臂交接、右臂放置及复位。一次完整运行的 12 次 MoveIt 运动请求全部成功，物体最终位置约为 (0.3474, -0.2048, 0.4374) m，距设定放置点约 6.1 mm。

图形桌面再次完成全流程，12 次 MoveIt 运动请求全部成功，最终放置误差约 4.6 mm。

如需隐藏仿真窗口运行：

```bash
ros2 launch zekeep_dual_arm bringup_all.launch.py headless:=true
```

模型文件与规划参数保持原值。实际接触抓取和真机运行待验证。
