#!/usr/bin/env python3
"""任务一：单点导航测试。发送目标点 -> 等待结果 -> 记录误差/耗时/结果到 CSV。"""

import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

STATUS_TEXT = {
    GoalStatus.STATUS_SUCCEEDED: "成功",
    GoalStatus.STATUS_ABORTED: "失败",
    GoalStatus.STATUS_CANCELED: "取消",
}


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class SingleGoalTest(Node):
    def __init__(self, namespace):
        super().__init__("single_goal_test", parameter_overrides=[])
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(
            self, NavigateToPose, f"/{namespace}/navigate_to_pose"
        )

    def get_robot_pose(self):
        tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        t = tf.transform.translation
        yaw = yaw_from_quaternion(tf.transform.rotation)
        return t.x, t.y, yaw

    def wait_for_pose(self, timeout=10.0):
        end = time.monotonic() + timeout
        last_err = None
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                return self.get_robot_pose()
            except Exception as e:
                last_err = e
        raise RuntimeError(f"无法获取 map->base_footprint 的 TF，请检查定位是否启动: {last_err}")


def main():
    parser = argparse.ArgumentParser(description="单点导航测试")
    parser.add_argument("x", type=float, help="目标 x (map 系, 米)")
    parser.add_argument("y", type=float, help="目标 y (map 系, 米)")
    parser.add_argument("--yaw", type=float, default=0.0, help="目标朝向 (度)")
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--timeout", type=float, default=300.0, help="超时 (仿真秒)")
    parser.add_argument("--csv", default="nav_task1_log.csv")
    args = parser.parse_args()

    rclpy.init(
        args=[
            "--ros-args",
            "-r", f"/tf:=/{args.namespace}/tf",
            "-r", f"/tf_static:=/{args.namespace}/tf_static",
        ]
    )
    node = SingleGoalTest(args.namespace)

    print("等待导航 action 服务器...")
    if not node.client.wait_for_server(timeout_sec=30.0):
        print("错误: navigate_to_pose 服务器不可用，先启动导航 bringup")
        sys.exit(1)

    x0, y0, yaw0 = node.wait_for_pose()
    print(f"起点: x={x0:.3f}, y={y0:.3f}, yaw={math.degrees(yaw0):.1f}°")

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = args.x
    goal.pose.pose.position.y = args.y
    yaw_rad = math.radians(args.yaw)
    goal.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
    goal.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
    goal.behavior_tree = ""

    print(f"发送目标: x={args.x}, y={args.y}, yaw={args.yaw}°")
    send_future = node.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future)
    goal_handle = send_future.result()
    if not goal_handle.accepted:
        print("错误: 目标被拒绝（目标点可能在障碍物/未知区域）")
        sys.exit(1)

    t_start = node.get_clock().now()
    result_future = goal_handle.get_result_async()
    canceled = False
    try:
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.2)
            elapsed = (node.get_clock().now() - t_start).nanoseconds / 1e9
            if elapsed > args.timeout:
                print(f"超时 ({args.timeout}s)，取消目标")
                goal_handle.cancel_goal_async()
                canceled = True
                break
    except KeyboardInterrupt:
        print("手动取消目标")
        goal_handle.cancel_goal_async()
        canceled = True

    while rclpy.ok() and not result_future.done():
        rclpy.spin_once(node, timeout_sec=0.2)

    duration = (node.get_clock().now() - t_start).nanoseconds / 1e9
    status = result_future.result().status
    result_text = "取消" if canceled else STATUS_TEXT.get(status, f"未知({status})")

    x1, y1, yaw1 = node.wait_for_pose()
    pos_err = math.hypot(x1 - args.x, y1 - args.y)
    yaw_err = abs(wrap_angle(yaw1 - yaw_rad))

    print("\n===== 任务一结果 =====")
    print(f"目标点:   ({args.x:.3f}, {args.y:.3f}, {args.yaw:.1f}°)")
    print(f"停止位姿: ({x1:.3f}, {y1:.3f}, {math.degrees(yaw1):.1f}°)")
    print(f"位置误差: {pos_err:.3f} m")
    print(f"朝向误差: {math.degrees(yaw_err):.1f}°")
    print(f"耗时:     {duration:.1f} s (仿真时间)")
    print(f"结果:     {result_text}")

    new_file = not os.path.exists(args.csv)
    with open(args.csv, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(
                ["时间", "目标x", "目标y", "目标yaw_deg", "实际x", "实际y",
                 "实际yaw_deg", "位置误差_m", "朝向误差_deg", "耗时_s", "结果"]
            )
        w.writerow(
            [datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
             f"{args.x:.3f}", f"{args.y:.3f}", f"{args.yaw:.1f}",
             f"{x1:.3f}", f"{y1:.3f}", f"{math.degrees(yaw1):.1f}",
             f"{pos_err:.3f}", f"{math.degrees(yaw_err):.1f}",
             f"{duration:.1f}", result_text]
        )
    print(f"已记录到 {os.path.abspath(args.csv)}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()