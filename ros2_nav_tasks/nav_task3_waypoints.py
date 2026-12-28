#!/usr/bin/env python3
"""任务三：路点导航测试（基于 Nav2 NavigateToPose 按顺序执行路点）。

特点：
- 路线至少 4 个路点（map 坐标系），第一个路点靠近起点，途中至少转弯一次。
- 逐点记录动作结果、实际停止位姿、位置误差、朝向误差、耗时，并写入 CSV。
- 若某个路点失败或超时，立即在失败位置停止并结束整次任务。
"""

import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

STATUS_TEXT = {
    GoalStatus.STATUS_SUCCEEDED: "成功",
    GoalStatus.STATUS_ABORTED: "失败",
    GoalStatus.STATUS_CANCELED: "取消",
}

DEFAULT_WAYPOINTS = [
    (0.50, -0.50, 0.0),    # 点1：靠近起点
    (1.65, -3.26, -90.0),  # 点2：向南行进并转向
    (4.25, -4.46, 0.0),    # 点3：转弯向东
    (5.25, -4.46, 0.0),    # 点4：空旷终点
]


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class WaypointRunner(Node):
    def __init__(self, namespace):
        super().__init__("waypoint_runner", parameter_overrides=[])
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
        raise RuntimeError(f"无法获取 map->base_footprint 的 TF: {last_err}")


def main():
    parser = argparse.ArgumentParser(description="任务三：顺序路点导航")
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--timeout", type=float, default=60.0, help="单点超时 (仿真秒)")
    parser.add_argument("--csv", default="nav_task3_log.csv")
    args = parser.parse_args()

    waypoints = DEFAULT_WAYPOINTS

    rclpy.init(
        args=[
            "--ros-args",
            "-r", f"/tf:=/{args.namespace}/tf",
            "-r", f"/tf_static:=/{args.namespace}/tf_static",
        ]
    )
    node = WaypointRunner(args.namespace)

    print("等待导航 action 服务器...")
    if not node.client.wait_for_server(timeout_sec=30.0):
        print("错误: navigate_to_pose 服务器不可用，请先启动导航")
        sys.exit(1)

    x0, y0, yaw0 = node.wait_for_pose()
    print(f"起点位姿: x={x0:.3f}, y={y0:.3f}, yaw={math.degrees(yaw0):.1f}°")
    print(f"共 {len(waypoints)} 个路点，开始顺序执行...\n")

    rows = []
    all_ok = True
    total_duration = 0.0

    for idx, (gx, gy, gyaw_deg) in enumerate(waypoints, start=1):
        gyaw_rad = math.radians(gyaw_deg)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(gyaw_rad / 2.0)
        goal.pose.pose.orientation.w = math.cos(gyaw_rad / 2.0)
        goal.behavior_tree = ""

        print(f"[路点 {idx}/{len(waypoints)}] 发送目标: ({gx:.2f}, {gy:.2f}, {gyaw_deg:.1f}°)")
        send_future = node.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            rx, ry, ryaw = node.wait_for_pose()
            print(f"[路点 {idx}] 目标被拒绝，在当前位置停止并结束任务。")
            rows.append([datetime.now().strftime("%Y-%m-%d %H:%M:%S"), idx, gx, gy, gyaw_deg,
                         f"{rx:.3f}", f"{ry:.3f}", f"{math.degrees(ryaw):.1f}",
                         "-", "-", "0.0", "拒绝"])
            all_ok = False
            break

        t_start = time.monotonic()
        result_future = goal_handle.get_result_async()
        canceled = False
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.2)
            elapsed = time.monotonic() - t_start
            if elapsed > args.timeout:
                print(f"[路点 {idx}] 超时 ({args.timeout}s)，取消目标并停止任务。")
                goal_handle.cancel_goal_async()
                canceled = True
                break

        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.2)

        duration = time.monotonic() - t_start
        total_duration += duration
        status = result_future.result().status
        result_text = "超时取消" if canceled else STATUS_TEXT.get(status, f"未知({status})")

        rx, ry, ryaw = node.wait_for_pose()
        pos_err = math.hypot(rx - gx, ry - gy)
        yaw_err = abs(wrap_angle(ryaw - gyaw_rad))

        print(
            f"[路点 {idx}] 结果={result_text} | 停止=({rx:.3f}, {ry:.3f}, {math.degrees(ryaw):.1f}°) | "
            f"位置误差={pos_err:.3f} m | 朝向误差={math.degrees(yaw_err):.1f}° | 耗时={duration:.1f} s"
        )
        rows.append([
            datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            idx, f"{gx:.3f}", f"{gy:.3f}", f"{gyaw_deg:.1f}",
            f"{rx:.3f}", f"{ry:.3f}", f"{math.degrees(ryaw):.1f}",
            f"{pos_err:.3f}", f"{math.degrees(yaw_err):.1f}",
            f"{duration:.1f}", result_text,
        ])

        if canceled or status != GoalStatus.STATUS_SUCCEEDED:
            print(f"\n路点 {idx} 未成功，机器人在当前位置停止，提前结束本次任务。")
            all_ok = False
            break

    overall = "全部完成" if all_ok else "中途停止"
    print("\n===== 任务三汇总 =====")
    print(f"整条路线状态: {overall}")
    print(f"完成路点数:   {sum(1 for r in rows if r[-1] == '成功')}/{len(waypoints)}")
    print(f"总耗时:       {total_duration:.1f} s (真实时间)")

    with open(args.csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "时间", "路点序号", "目标x", "目标y", "目标yaw_deg",
            "实际x", "实际y", "实际yaw_deg", "位置误差_m", "朝向误差_deg", "耗时_s", "结果"
        ])
        w.writerows(rows)
    print(f"已记录到 {os.path.abspath(args.csv)}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
