#!/usr/bin/env python3
"""路线 B：同场部署的经典基线驱动节点（Nav2 / DWB）。

与 ppo_nav_node.py 采集口径一致：以相同频率记录 odom 轨迹，结束后写 CSV + status。

用法：
    python3 gazebo/dwb_driver.py --ros-args \
        -p goal_x:=3.5 -p goal_y:=2.0 \
        -p log_csv:=/tmp/dwb_traj.csv -p status_file:=/tmp/dwb_status.json
"""

from __future__ import annotations

import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

STATUS_SUCCEEDED = 4


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DwbDriver(Node):
    def __init__(self):
        super().__init__("dwb_driver")
        self.declare_parameter("goal_x", 0.0)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("goal_yaw", 0.0)
        self.declare_parameter("odom_topic", "/red_standard_robot1/robot_base/odom")
        self.declare_parameter("record_rate", 10.0)
        self.declare_parameter("max_steps", 600)
        # 墙钟兜底：个别运行的 odom 时间戳会"冻结"（仿真时钟未推进/上轮残留），
        # 只用仿真时间判超时会**永久挂起**，所以再加一个墙钟上限。
        self.declare_parameter("wall_timeout", 75.0)
        self.wall_timeout = float(self.get_parameter("wall_timeout").value)
        # ★等待动作服务器的墙钟上限：`wait_for_server()` 默认**无限等待**，而它跑在
        #   `main()` 的 spin 循环**之外**，所以 `tick()` 里的墙钟兜底根本没有机会执行。
        #   实测（2026-10-14，MPPI 第 8 次运行 bottom_r2）：DDS 发现偶发失败时，
        #   driver 会一直卡在"等待动作服务器"，直到外层 `run_dwb_gazebo.sh` 的 120 s
        #   等待把它 kill 掉 → 该次运行**静默缺失**（既无 status 也无 traj）。
        #   这里改成有界等待，超时即写 status（result=no_action_server）退出。
        self.declare_parameter("server_wait", 45.0)
        self.server_wait = float(self.get_parameter("server_wait").value)
        self.declare_parameter("log_csv", "")
        self.declare_parameter("status_file", "")

        p = self.get_parameter
        self.goal = np.array([p("goal_x").value, p("goal_y").value])
        self.goal_yaw = float(p("goal_yaw").value)
        self.max_steps = int(p("max_steps").value)
        self.log_csv = p("log_csv").value
        self.status_file = p("status_file").value
        self.t_wall0 = time.time()      # 墙钟起点（兜底超时用）

        self.rows = []
        self.steps = 0
        self.done = False
        self.result = "no_result"
        self.odom = None
        self.t_start_sim = None
        self.retries = 0
        self.retry_timer = None
        self.create_subscription(Odometry, p("odom_topic").value, self.on_odom, 10)
        self.create_timer(1.0 / float(p("record_rate").value), self.tick)

        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.get_logger().info(f"等待 navigate_to_pose 动作服务器（上限 {self.server_wait:.0f}s）...")
        if not self.client.wait_for_server(timeout_sec=self.server_wait):
            self.get_logger().error(
                f"{self.server_wait:.0f}s 内未发现 navigate_to_pose 动作服务器，放弃本次运行"
                f"（记为 no_action_server，避免整批卡住/该次静默缺失）")
            self.finish("no_action_server")
            return
        self.get_logger().info("已连接，发送目标 ...")
        self._send_goal()

    # ------------------------------------------------------------------
    def on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _send_goal(self) -> None:
        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(self.goal[0])
        pose.pose.position.y = float(self.goal[1])
        pose.pose.orientation.z = math.sin(self.goal_yaw / 2.0)
        pose.pose.orientation.w = math.cos(self.goal_yaw / 2.0)
        goal_msg.pose = pose
        self._send_future = self.client.send_goal_async(goal_msg)
        self._send_future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self.retries += 1
            if self.retries <= 6:
                self.get_logger().warn(f"目标被拒绝，3 秒后重试（{self.retries}/6）")
                self.retry_timer = self.create_timer(3.0, self._retry_once)
                return
            self.get_logger().error("目标多次被拒绝")
            self.finish("rejected")
            return
        self.get_logger().info("目标已接受")
        self._result_future = handle.get_result_async()
        self._result_future.add_done_callback(self._result_cb)

    def _retry_once(self) -> None:
        if self.retry_timer is not None:
            self.retry_timer.cancel()
            self.destroy_timer(self.retry_timer)
            self.retry_timer = None
        self._send_goal()

    def _result_cb(self, future) -> None:
        status = future.result().status
        self.result = "succeeded" if status == STATUS_SUCCEEDED else f"aborted({status})"
        self.finish(self.result)

    def tick(self) -> None:
        if self.done:
            return
        # ★墙钟兜底必须放在最前面：无论 odom 是否到达都要能结束。
        #   （原先超时判断写在 "if self.odom is None: return" 之后，
        #     一旦 odom 没到/时间戳冻结就**永远不超时**，整个批处理会卡住）
        if self.t_wall0 is not None and (time.time() - self.t_wall0) >= self.wall_timeout:
            self.get_logger().warn(
                f"墙钟超时 {self.wall_timeout:.0f}s（已收到 odom={self.odom is not None}），"
                f"按 timeout 结束")
            self.finish("timeout")
            return
        if self.odom is None:
            return
        pos = self.odom.pose.pose.position
        yaw = yaw_from_quat(self.odom.pose.pose.orientation)
        st = self.odom.header.stamp
        t_sim = st.sec + st.nanosec * 1e-9
        if self.t_start_sim is None:
            self.t_start_sim = t_sim
        dist = float(np.hypot(self.goal[0] - pos.x, self.goal[1] - pos.y))
        self.rows.append([f"{t_sim:.3f}", f"{pos.x:.4f}", f"{pos.y:.4f}", f"{yaw:.4f}",
                          "", "", "", "", f"{dist:.4f}"])
        self.steps += 1
        # 用仿真时间判定超时（与 PPO 口径一致）
        if (t_sim - self.t_start_sim) >= self.max_steps * 0.1:
            self.result = "timeout"
            self.finish(self.result)

    def finish(self, result: str) -> None:
        if self.done:
            return
        self.done = True
        self.result = result
        if self.log_csv and self.rows:
            with open(self.log_csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t_sim", "x", "y", "yaw", "vx_cmd", "vy_cmd", "w_cmd",
                            "min_lidar_range", "dist_to_goal"])
                w.writerows(self.rows)
        if self.status_file:
            os.makedirs(os.path.dirname(os.path.abspath(self.status_file)), exist_ok=True)
            with open(self.status_file, "w") as f:
                last = self.rows[-1] if self.rows else None
                json.dump({"result": result, "steps": self.steps,
                           "final_dist_to_goal": float(last[8]) if last else None,
                           "final_x": float(last[1]) if last else None,
                           "final_y": float(last[2]) if last else None}, f)
        self.get_logger().info(f"结束：{result}  步数={self.steps}")


def main():
    rclpy.init()
    node = DwbDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
