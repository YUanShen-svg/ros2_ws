#!/usr/bin/env python3
"""
一键启动小乌龟跟随（第七节课作业）

一次 ros2 launch 启动 5 个程序：
  1. turtlesim/turtlesim_node        打开模拟器，创建 turtle1，提供 /spawn 服务
  2. turtle_bringup/spawn_robotz     等 /spawn 就绪后，调用它生成 robotz
  3. my_turtle/turtle_tf_broadcaster 读 turtle1 与 robotz 的位姿，广播 TF
  4. my_turtle/turtle_follower       查 TF，算速度，驱动 robotz 跟随 turtle1
  5. turtlesim/turtle_teleop_key     在可交互终端里用方向键控制 turtle1

启动：ros2 launch turtle_bringup turtle_follow.launch.py
"""

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

# 被跟随的乌龟（leader）与要生成并跟随的乌龟（follower）。
# my_turtle 的 broadcaster/follower 已改成参数化版本（见「坑 2」），
# 这里通过 parameters 把 robotz 传给它们，不再依赖写死的 turtle2。
LEADER = "turtle1"
FOLLOWER = "robotz"


def generate_launch_description():
    # ---------------- 1. 模拟器 ----------------
    turtlesim = Node(
        package="turtlesim",
        executable="turtlesim_node",
        name="turtlesim",          # 节点名固定，方便 ros2 node info /turtlesim
        output="screen",
    )

    # ---------------- 2. 生成 robotz ----------------
    spawn = Node(
        package="turtle_bringup",
        executable="spawn_robotz",
        name="spawn_robotz",
        output="screen",
    )

    # ---------------- 3. 位姿 → TF ----------------
    broadcaster = Node(
        package="my_turtle",
        executable="turtle_tf_broadcaster",
        name="turtle_tf_broadcaster",
        output="screen",
        parameters=[{
            "turtle1_name": LEADER,
            "turtle2_name": FOLLOWER,
        }],
    )

    # ---------------- 4. 跟随控制 ----------------
    follower = Node(
        package="my_turtle",
        executable="turtle_follower",
        name="turtle_follower",
        output="screen",
        parameters=[{
            "leader_name": LEADER,
            "follower_name": FOLLOWER,
        }],
    )

    # ---------------- 5. 键盘控制 ----------------
    # turtlesim 的 turtle_teleop_key 只在 stdin 是终端时才收方向键；
    # launch 默认会让它拿不到终端，所以这里给它开一个独立终端窗口。
    # 本机没有 xterm（且无 sudo 安装），改用 Ubuntu 自带的 gnome-terminal。
    teleop = Node(
        package="turtlesim",
        executable="turtle_teleop_key",
        name="teleop_turtle",
        prefix="gnome-terminal --",
        output="screen",
    )

    # ---------------- 启动顺序编排 ----------------
    # spawn_robotz 是"发一次请求就退出"的一次性节点：
    # 只有它成功结束（exit 0）后，再起广播器和跟随器，
    # 这样 broadcaster/follower 一启动就能找到 robotz 的 TF，不会先刷一堆报错。
    start_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[
                broadcaster,
                follower,
            ],
        )
    )

    return LaunchDescription([
        turtlesim,
        spawn,
        start_after_spawn,
        teleop,
    ])
