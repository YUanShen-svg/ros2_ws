# ROS2 Nav2 导航作业记录（rmuc_2025 仿真）

这是用 Ubuntu 22.04 + ROS2 Humble 跑通的三个仿真导航任务：单点导航、停发非核心 TF、顺序路点导航。代码和实验记录都放在 `ros2_nav_tasks/` 里了。

## 环境和改了什么

- 系统：Ubuntu 22.04.5 LTS (`6.8.0-149-generic x86_64`)
- ROS 2：Humble
- Nav2：`ros-humble-navigation2` / `ros-humble-nav2-bringup` (`1.1.20-1jammy.20261123`)
- 仿真：`rmu_gazebo_simulator`（Ignition Gazebo，地图 `rmuc_2025`）
- 命名空间：`/red_standard_robot1`

相对上游主要改了这些地方：
- 原工作空间 `~/Documents/Qoder/2026-12-15/f4cc807c/pb2025_sentry_nav` 里面原本就有 `loam_interface`（开了 `use_ground_truth`）、`fake_vel_transform`、`sensor_scan_generation`、`nav2_params.yaml`、`slam_launch.py` 等改动，我没动它们。
- 自己补/改的脚本都在 `ros2_nav_tasks/`：
  - `nav_task1_single_goal.py`：原来跑的时候一直查不到 TF，后来发现要加 `/tf:=/red_standard_robot1/tf` 和 `/tf_static:=/red_standard_robot1/tf_static` 的 remap；另外 `use_sim_time=True` 时刚启动还没收到 `/clock`，用仿真时间等 TF 会直接超时退出，改成了 `time.monotonic()` 计时。
  - `nav_task3_waypoints.py`：因为 `pb2025_sentry_nav` 里没找到现成的路点脚本，就自己写了一个顺序调用 `/red_standard_robot1/navigate_to_pose` 的脚本，走完一个点记一次误差，失败或者超时就直接取消并停下来。
  - `tf_tree_before.txt` 和 `tf_tree_after.txt`：任务二导出前后的 TF 树。
  - `nav_task1_log.csv`、`nav_task2_log.csv`、`nav_task3_log.csv`：三次任务跑出来的记录。

---

## 怎么跑起来

### 1. 先开 Gazebo（终端 1）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

### 2. 再开 Nav2（终端 2）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 \
  prior_pcd_file:=~/Documents/Qoder/2026-12-28/532ce222/rmuc_2025_prior.pcd \
  use_rviz:=False
```

开 RViz 在虚拟机里太卡了，而且有时候会导致 `component_container_isolated` 崩掉，所以我加了 `use_rviz:=False`。

### 3. 关掉 `small_gicp_relocalization`，改发静态 `map -> odom`（终端 3）
这个地方踩了挺久的坑：之前用 `gen_prior_pcd.py` 生成的先验点云高度只到 `1.25m`，但仿真雷达点云最高有 `14m` 多，导致 `small_gicp` 一直报 `GICP did not converge`，还把容器卡住报 TF 时间戳错误。因为 `loam_interface` 已经开了 `use_ground_truth: True`，而且原点跟地图刚好对得上，所以干脆把 `small_gicp` 卸载掉，直接发一个静态 `map -> odom = (0,0,0)`：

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

### 4. 跑任务一（单点导航）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
cd ~/Documents/Qoder/2026-12-28/532ce222
python3 nav_task1_single_goal.py 1.65 -3.26 --yaw 0 --timeout 120 --csv nav_task1_log.csv
```

### 5. 跑任务二（停掉非核心 TF 再测同一个点）
```bash
pkill -f robot_state_publisher

# 只把必须的两个静态 TF 补回来
ros2 run tf2_ros static_transform_publisher \
  --x 0.0 --y 0.0 --z 0.076 --qx 0.0 --qy 0.0 --qz 0.0 --qw 1.0 \
  --frame-id base_footprint --child-frame-id chassis \
  --ros-args -r /tf_static:=/red_standard_robot1/tf_static &

ros2 run tf2_ros static_transform_publisher \
  --x 0.16 --y 0.0 --z 0.18 \
  --qx 0.18301270189221933 --qy 0.1830127018922193 --qz 0.6830127018922193 --qw 0.6830127018922194 \
  --frame-id chassis --child-frame-id front_mid360 \
  --ros-args -r /tf_static:=/red_standard_robot1/tf_static &

python3 nav_task1_single_goal.py 1.65 -3.26 --yaw 0 --timeout 120 --csv nav_task2_log.csv
```

### 6. 跑任务三（路点导航）
```bash
source /opt/ros/humble/setup.bash
source ~/Documents/Qoder/2026-12-15/f4cc807c/install/setup.bash
cd ~/Documents/Qoder/2026-12-28/532ce222
python3 nav_task3_waypoints.py --timeout 60 --csv nav_task3_log.csv
```

---

## 配置原文（地图 / 初始位姿 / 坐标系 / 容差和超时）

地图 `rmuc_2025.yaml`：
```yaml
image: rmuc_2025.pgm
mode: trinary
resolution: 0.05
origin: [-3.58, -9.44, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

机器人初始位姿 `gz_world.yaml`：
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

坐标系、到达容差和超时 `nav2_params.yaml`：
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
这里 `yaw_goal_tolerance` 是 `6.28`，也就是不卡死车头朝向（全向底盘直接平动就能走），所以主要看位置误差是不是在 `0.15m` 以内。

---

## 任务一：单点导航记录

目标点选的是 `(1.65, -3.26, 0°)`，在地图上是空旷区域（离障碍物大概 `1.68m`）。

`nav_task1_log.csv` 里的记录：
- `2026-12-28 16:53:19`：目标 `(1.650, -3.260, 0.0°)`，停在 `(1.734, -3.167, 0.1°)`，位置误差 `0.126 m`，朝向误差 `0.1°`，耗时 `2.4 s`，结果 **成功**
- `2026-12-28 17:02:03`：目标 `(1.650, -3.260, 0.0°)`，停在 `(1.720, -3.153, 0.1°)`，位置误差 `0.128 m`，朝向误差 `0.1°`，耗时 `2.2 s`，结果 **成功**
- `2026-12-28 17:02:19`：目标 `(5.250, -4.460, 0.0°)`，停在 `(5.223, -4.347, 0.1°)`，位置误差 `0.116 m`，朝向误差 `0.1°`，耗时 `2.2 s`，结果 **成功**
- `2026-12-28 17:02:51`：目标 `(4.250, -4.460, 0.0°)`，停在 `(4.318, -4.430, 0.4°)`，位置误差 `0.074 m`，朝向误差 `0.4°`，耗时 `1.1 s`，结果 **成功**

运行截图：

![任务一单点导航运行截图](ros2_nav_tasks/task1_result.jpg)

---

## 任务二：停发非核心 TF

修改前的 TF 树导出在 `tf_tree_before.txt`（一共 26 条边，dynamic=9, static=17），修改后的在 `tf_tree_after.txt`（只剩 5 条边，dynamic=2, static=3）。

留下来的 5 条核心 TF：
1. `map -> odom` [static]
2. `odom -> base_footprint` [dynamic]
3. `base_footprint -> gimbal_yaw_fake` [dynamic]
4. `base_footprint -> chassis` [static]
5. `chassis -> front_mid360` [static]

停掉的 21 条非核心 TF 和原因：
- `chassis -> armor_support_frame_0..3 -> armor_0..3`（8 条）：装甲板模型和受击位置，导航用不到。
- `chassis -> front_left/right_wheel、rear_left/right_wheel`（4 条）：轮子转动显示用的，导航只看底盘坐标系。
- `chassis -> gimbal_yaw_odom -> gimbal_pitch_odom -> gimbal_yaw -> gimbal_pitch`（4 条）：云台那串关节，当前导航用的是 `gimbal_yaw_fake`，`small_gicp` 也卸载了，`collision_monitor` 没开，所以没用到。
- `gimbal_pitch -> front_industrial_camera -> front_industrial_camera_optical_frame`（2 条）：相机坐标系，导航没用。
- `chassis -> front_rplidar_a2`（1 条）：2D 雷达，这里代价地图只用了 `front_mid360` 的点云。
- `chassis -> light_indicator`（1 条）：灯条装饰。
- `gimbal_pitch -> speed_monitor`（1 条）：发射测速模块。

停完以后再跑任务一同一个点 `(1.65, -3.26, 0°)`（记录在 `nav_task2_log.csv`）：
- 起点 `(4.052, -4.431, 0.4°)`
- 停在 `(1.648, -3.376, 0.1°)`
- 位置误差 `0.116 m`（在 `0.15 m` 容差内）
- 朝向误差 `0.1°`
- 耗时 `1.7 s`
- 结果：**成功**

---

## 任务三：路点导航

选了 4 个路点（第一个靠近原点，中间转弯）：
1. `(0.50, -0.50, 0.0°)`
2. `(1.65, -3.26, -90.0°)`
3. `(4.25, -4.46, 0.0°)`
4. `(5.25, -4.46, 0.0°)`

如果中间某个点失败或者超时，脚本会直接取消目标并停止，不会继续往下一个点走。

运行记录（`nav_task3_log.csv`）：
- 路点 1：停在 `(0.569, -0.620, -0.1°)`，位置误差 `0.138 m`，朝向误差 `0.1°`，耗时 `2.2 s`，**成功**
- 路点 2：停在 `(1.744, -3.174, 0.0°)`，位置误差 `0.127 m`，朝向误差 `90.0°`，耗时 `2.4 s`，**成功**
- 路点 3：停在 `(4.245, -4.337, -0.0°)`，位置误差 `0.123 m`，朝向误差 `0.0°`，耗时 `2.0 s`，**成功**
- 路点 4：停在 `(5.160, -4.411, 0.1°)`，位置误差 `0.102 m`，朝向误差 `0.1°`，耗时 `1.1 s`，**成功**

整条路线 4/4 全部完成，总耗时 `7.6 s`。

---

## 样例输入和输出

输入：
```bash
python3 nav_task3_waypoints.py --timeout 60 --csv nav_task3_log.csv
```

输出大概长这样：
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
