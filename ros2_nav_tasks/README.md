# ROS 2 + Nav2（rmuc_2025 仿真）三项导航任务交付文档

## 1. 环境版本与相对上游的改动范围

| 项目 | 版本 |
| --- | --- |
| 操作系统 | Ubuntu 22.04.5 LTS (`6.8.0-149-generic x86_64`) |
| ROS 2 | Humble |
| Nav2 | `ros-humble-navigation2` / `ros-humble-nav2-bringup` `1.1.20-1jammy.20261123` |
| 仿真器 | Ignition Gazebo（`rmu_gazebo_simulator`，场地 `rmuc_2025`） |
| 机器人命名空间 | `/red_standard_robot1` |

### 相对上游的改动范围
- **上游工作空间** `~/Documents/Qoder/2026-12-15/f4cc807c/pb2025_sentry_nav` 中已存在的本地改动（本次未破坏）：
  - `loam_interface`：新增 `use_ground_truth` 模式（订阅 `chassis_odometry_gt` 发布 `odom -> base_footprint`）
  - `fake_vel_transform`、`sensor_scan_generation`、`pb2025_nav_bringup/config/simulation/nav2_params.yaml`、`pb2025_nav_bringup/launch/slam_launch.py`、`rviz/nav2_default_view.rviz`、`point_lio`
- **本次任务新增/修复的脚本与材料**（位于本目录，虚拟机路径 `~/Documents/Qoder/2026-12-28/532ce222`）：
  1. 修复 `nav_task1_single_goal.py`：补充命名空间 TF remap（`/tf:=/red_standard_robot1/tf`、`/tf_static:=/red_standard_robot1/tf_static`），并将 `wait_for_pose()` 启动超时判断从仿真时间改为 `time.monotonic()`，避免 `use_sim_time=True` 下未收到 `/clock` 导致立即超时。
  2. 新增 `nav_task3_waypoints.py`：基于 Nav2 `NavigateToPose` 按顺序执行至少 4 个路点，单点失败或超时立即取消并在当前位置停止、结束本次任务，逐点记录结果与误差到 CSV。
  3. 导出 `tf_tree_before.txt`（修改前 26 条边）和 `tf_tree_after.txt`（修改后 5 条核心边）。
  4. 保存 `nav_task1_log.csv`、`nav_task2_log.csv`、`nav_task3_log.csv`。

---

## 2. 仿真启动命令与三项任务运行命令

### 2.1 启动 Gazebo 仿真（终端 1）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

### 2.2 启动 Nav2 导航栈（终端 2）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 \
  prior_pcd_file:=~/Documents/Qoder/2026-12-28/532ce222/rmuc_2025_prior.pcd \
  use_rviz:=False
```

### 2.3 卸载不收敛的 `small_gicp_relocalization` 并发布静态 `map -> odom`（终端 3）
> 原因：`rmuc_2025_prior.pcd` 仅包含 `z ∈ [0, 1.25] m` 的点云，而仿真雷达扫描最高达 `14.29 m`，叠加 `loadGlobalMap` 额外坐标变换导致 GICP 持续不收敛并阻塞 `nav2_container` 引发 TF 外推错误；在 `loam_interface` 已开启 `use_ground_truth: True` 且原点与地图系重合的前提下，使用静态 `map -> odom = (0, 0, 0)` 最稳定。

```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash

ID=$(ros2 component list | grep small_gicp_relocalization | awk '{print $1}')
ros2 component unload /red_standard_robot1/nav2_container "$ID"

ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id map --child-frame-id odom \
  --ros-args -r /tf_static:=/red_standard_robot1/tf_static
```

### 2.4 任务一：单点导航（终端 4）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
cd ~/Documents/Qoder/2026-12-28/532ce222
python3 nav_task1_single_goal.py 1.65 -3.26 --yaw 0 --timeout 120 --csv nav_task1_log.csv
```

### 2.5 任务二：停发非核心 TF 并验证
```bash
# 停止 robot_state_publisher（停发 21 条非核心 TF）
pkill -f robot_state_publisher

# 仅补回 2 条核心静态 TF
ros2 run tf2_ros static_transform_publisher \
  --x 0.0 --y 0.0 --z 0.076 --qx 0.0 --qy 0.0 --qz 0.0 --qw 1.0 \
  --frame-id base_footprint --child-frame-id chassis \
  --ros-args -r /tf_static:=/red_standard_robot1/tf_static &

ros2 run tf2_ros static_transform_publisher \
  --x 0.16 --y 0.0 --z 0.18 \
  --qx 0.18301270189221933 --qy 0.1830127018922193 --qz 0.6830127018922193 --qw 0.6830127018922194 \
  --frame-id chassis --child-frame-id front_mid360 \
  --ros-args -r /tf_static:=/red_standard_robot1/tf_static &

# 用任务一同一个目标点验证
python3 nav_task1_single_goal.py 1.65 -3.26 --yaw 0 --timeout 120 --csv nav_task2_log.csv
```

### 2.6 任务三：路点导航（4 个路点，失败/超时即停）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
cd ~/Documents/Qoder/2026-12-28/532ce222
python3 nav_task3_waypoints.py --timeout 60 --csv nav_task3_log.csv
```

---

## 3. 配置原文（地图、初始位姿、坐标系、到达容差与超时）

### 地图（`pb2025_nav_bringup/map/simulation/rmuc_2025.yaml`）
```yaml
image: rmuc_2025.pgm
mode: trinary
resolution: 0.05
origin: [-3.58, -9.44, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

### 仿真机器人初始位姿（`rmu_gazebo_simulator/config/gz_world.yaml`）
```yaml
world: "rmuc_2025"
rmuc_2025:
  - name: "red_standard_robot1"
    color: "red"
    x_pose: "3.4"
    y_pose: "9.5"
    z_pose: "0.28"
    yaw: "0.0"
```

### 坐标系、容差与超时（`pb2025_nav_bringup/config/simulation/nav2_params.yaml`）
```yaml
loam_interface:
  ros__parameters:
    use_sim_time: True
    odom_frame: "odom"
    base_frame: "base_footprint"
    lidar_frame: "front_mid360"
    use_ground_truth: True
    gt_odom_topic: "chassis_odometry_gt"

local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: odom
      robot_base_frame: gimbal_yaw_fake
      sensor_frame: front_mid360

global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map
      robot_base_frame: gimbal_yaw_fake
      sensor_frame: front_mid360

controller_server:
  ros__parameters:
    progress_checker_plugins: ["progress_checker"]
    goal_checker_plugins: ["general_goal_checker"]
    progress_checker:
      required_movement_radius: 0.5
      movement_time_allowance: 10.0
    general_goal_checker:
      xy_goal_tolerance: 0.15
      yaw_goal_tolerance: 6.28
```
> 说明：`yaw_goal_tolerance: 6.28` 表示约 360° 全向允许（全向轮底盘不强制旋转车头对齐目标 yaw），因此位置误差均严格落在 `xy_goal_tolerance: 0.15 m` 以内。

---

## 4. 任务一记录（`nav_task1_log.csv`）

目标点选在 `rmuc_2025.pgm` 空旷区域：`(1.650, -3.260, 0.0°)`（距离障碍物净空 `1.68 m`）。

| 时间 | 目标点 (`map`) | 实际停止位姿 | 位置误差 | 朝向误差 | 耗时(s) | 结果 |
| --- | --- | --- | --- | --- | --- | --- |
| 2026-12-28 16:53:19 | `(1.650, -3.260, 0.0°)` | `(1.734, -3.167, 0.1°)` | `0.126 m` | `0.1°` | `2.4` | 成功 |
| 2026-12-28 17:02:03 | `(1.650, -3.260, 0.0°)` | `(1.720, -3.153, 0.1°)` | `0.128 m` | `0.1°` | `2.2` | 成功 |
| 2026-12-28 17:02:19 | `(5.250, -4.460, 0.0°)` | `(5.223, -4.347, 0.1°)` | `0.116 m` | `0.1°` | `2.2` | 成功 |
| 2026-12-28 17:02:51 | `(4.250, -4.460, 0.0°)` | `(4.318, -4.430, 0.4°)` | `0.074 m` | `0.4°` | `1.1` | 成功 |

---

## 5. 任务二：修改前后 TF 树与停发清单

- 修改前：`tf_tree_before.txt`（共 **26 条边**：`dynamic=9, static=17`）
- 修改后：`tf_tree_after.txt`（共 **5 条核心边**：`dynamic=2, static=3`）

### 保留的 5 条核心 TF
1. `map -> odom` `[static]`
2. `odom -> base_footprint` `[dynamic]`
3. `base_footprint -> gimbal_yaw_fake` `[dynamic]`
4. `base_footprint -> chassis` `[static]`
5. `chassis -> front_mid360` `[static]`

### 停发的 21 条非核心 TF 及依据
| 停发变换 | 数量 | 停发依据 |
| --- | --- | --- |
| `chassis -> armor_support_frame_0..3 -> armor_0..3` | 8 | 装甲板几何/受击显示，导航不查询 |
| `chassis -> front/rear_left/right_wheel` | 4 | 车轮旋转视觉动画，导航只依赖底盘参考系 |
| `chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw -> gimbal_pitch` | 4 | 云台关节树；当前使用 `gimbal_yaw_fake`，`small_gicp` 已卸载且 `collision_monitor` 未启用 |
| `gimbal_pitch -> front_industrial_camera -> front_industrial_camera_optical_frame` | 2 | 视觉自瞄相机坐标系，导航不查询 |
| `chassis -> front_rplidar_a2` | 1 | 2D 雷达，本仿真仅用 `front_mid360` 点云 |
| `chassis -> light_indicator` | 1 | 指示灯装饰件，无导航依赖 |
| `gimbal_pitch -> speed_monitor` | 1 | 发射测速模块，无导航依赖 |

### 任务二复验结果（`nav_task2_log.csv`）
- 目标点：`(1.650, -3.260, 0.0°)`（与任务一相同）
- 起点：`(4.052, -4.431, 0.4°)`
- 实际停止位姿：`(1.648, -3.376, 0.1°)`
- 位置误差：`0.116 m`（< `0.15 m`）
- 朝向误差：`0.1°`
- 耗时：`1.7 s`
- 结果：**成功**

---

## 6. 任务三：路点导航记录（`nav_task3_log.csv`）

路线（4 个空旷路点，第 1 个靠近起点，途中折线转弯）：
1. `(0.50, -0.50, 0.0°)`
2. `(1.65, -3.26, -90.0°)`
3. `(4.25, -4.46, 0.0°)`
4. `(5.25, -4.46, 0.0°)`

| 路点 | 目标点 (`map`) | 实际停止位姿 | 位置误差 | 朝向误差 | 耗时(s) | 结果 |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | `(0.500, -0.500, 0.0°)` | `(0.569, -0.620, -0.1°)` | `0.138 m` | `0.1°` | `2.2` | 成功 |
| 2 | `(1.650, -3.260, -90.0°)` | `(1.744, -3.174, 0.0°)` | `0.127 m` | `90.0°` | `2.4` | 成功 |
| 3 | `(4.250, -4.460, 0.0°)` | `(4.245, -4.337, -0.0°)` | `0.123 m` | `0.0°` | `2.0` | 成功 |
| 4 | `(5.250, -4.460, 0.0°)` | `(5.160, -4.411, 0.1°)` | `0.102 m` | `0.1°` | `1.1` | 成功 |

- **整条路线状态**：全部完成（`4/4`），总耗时 `7.6 s`。
- **异常/超时处理**：任一路点若被拒绝、失败或超时，脚本立即取消目标并在失败位置停止、终止后续路点，输出 `中途停止`。

---

## 7. 样例输入与预期输出

**输入命令**：
```bash
python3 nav_task3_waypoints.py --timeout 60 --csv nav_task3_log.csv
```

**预期输出**：
```text
等待导航 action 服务器...
起点位姿: x=1.321, y=-3.373, yaw=0.1°
共 4 个路点，开始顺序执行...

[路点 1/4] 发送目标: (0.50, -0.50, 0.0°)
[路点 1] 结果=成功 | 停止=(0.569, -0.620, -0.1°) | 位置误差=0.138 m | 朝向误差=0.1° | 耗时=2.2 s
[路点 2/4] 发送目标: (1.65, -3.26, -90.0°)
[路点 2] 结果=成功 | 停止=(1.744, -3.174, 0.0°) | 位置误差=0.127 m | 朝向误差=90.0° | 耗时=2.4 s
[路点 3/4] 发送目标: (4.25, -4.46, 0.0°)
[路点 3] 结果=成功 | 停止=(4.245, -4.337, -0.0°) | 位置误差=0.123 m | 朝向误差=0.0° | 耗时=2.0 s
[路点 4/4] 发送目标: (5.25, -4.46, 0.0°)
[路点 4] 结果=成功 | 停止=(5.160, -4.411, 0.1°) | 位置误差=0.102 m | 朝向误差=0.1° | 耗时=1.1 s

===== 任务三汇总 =====
整条路线状态: 全部完成
完成路点数:   4/4
总耗时:       7.6 s (真实时间)
已记录到 /home/mingchao/Documents/Qoder/2026-12-28/532ce222/nav_task3_log.csv
```
