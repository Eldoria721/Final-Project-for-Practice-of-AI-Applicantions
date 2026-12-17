#!/usr/bin/env python3
"""路线 B：PPO 策略的 ROS 2 部署节点（同场部署用）。

只依赖 rclpy + numpy（策略已导出为 npz，不需要 torch）。

接口（与训练环境严格一致）：
    订阅  /red_standard_robot1/rplidar_a2/scan   (sensor_msgs/LaserScan)
    订阅  /red_standard_robot1/robot_base/odom   (nav_msgs/Odometry)
    发布  /red_standard_robot1/cmd_vel           (geometry_msgs/Twist)
    观测  [lidar(64, /max_range), (gx,gy)/max_range, (vx,vy,w)/(vmax,vmax,wmax)]
          * 目标点在 odom 坐标系给出（参数 goal_x/goal_y），转到机体系
          * 速度分量用**上一条指令**（与训练一致：训练时 obs 用的也是刚下发的速度）

结束后写 status_file（JSON: success/timeout、步数），并把轨迹写 log_csv。

用法（由 run 脚本调用，也可单跑）：
    source /opt/ros/humble/setup.bash
    python3 gazebo/ppo_nav_node.py --ros-args \
        -p policy_file:=gazebo/policy_field.npz \
        -p goal_x:=7.0 -p goal_y:=4.0 \
        -p log_csv:=/tmp/ppo_traj.csv -p status_file:=/tmp/ppo_status.json
"""

from __future__ import annotations

import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# RMUA19 场地几何（与 env/rmua19_field.py 的 BOXES 一致；节点只依赖 numpy，故内联）
#   (中心x, 中心y, 尺寸x, 尺寸y)
BOXES = [
    (0.0, 2.6, 8.4, 0.2), (0.0, -2.6, 8.4, 0.2),
    (4.1, 0.0, 0.2, 5.4), (-4.1, 0.0, 0.2, 5.4),
    (0.0, 0.0, 1.0, 0.25), (-2.3, 1.375, 1.0, 0.25), (2.3, -1.375, 1.0, 0.25),
    (0.625, 2.0, 0.25, 1.0), (-0.625, -2.0, 0.25, 1.0),
    (2.475, 0.6, 0.25, 1.0), (-2.475, -0.6, 0.25, 1.0),
]


class PpoNavNode(Node):
    def __init__(self):
        super().__init__("ppo_nav")

        # ---- 参数 ----
        self.declare_parameter("policy_file", "")
        self.declare_parameter("scan_topic", "/red_standard_robot1/rplidar_a2/scan")
        self.declare_parameter("odom_topic", "/red_standard_robot1/robot_base/odom")
        self.declare_parameter("cmd_topic", "/red_standard_robot1/cmd_vel")
        self.declare_parameter("goal_x", 0.0)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("goal_radius", 0.30)
        self.declare_parameter("control_rate", 10.0)
        self.declare_parameter("max_steps", 400)
        self.declare_parameter("wall_timeout", 75.0)   # 墙钟兜底（防仿真时钟冻结导致挂起）
        self.declare_parameter("obs_source", "scan")   # scan=真实激光；map=由静态地图+里程计重建
        self.declare_parameter("robot_radius", 0.30)
        self.declare_parameter("log_csv", "")
        self.declare_parameter("status_file", "")

        p = self.get_parameter
        self.goal = np.array([p("goal_x").value, p("goal_y").value], dtype=np.float64)
        self.goal_radius = float(p("goal_radius").value)
        self.max_steps = int(p("max_steps").value)
        self.wall_timeout = float(p("wall_timeout").value)
        self.rate = float(p("control_rate").value)
        self.log_csv = p("log_csv").value
        self.status_file = p("status_file").value

        # ---- 载入策略 ----
        data = np.load(p("policy_file").value)
        self.meta = json.loads(str(data["meta"][0]))
        self.w0, self.b0 = data["w0"], data["b0"]
        self.w2, self.b2 = data["w2"], data["b2"]
        self.w_out, self.b_out = data["w_out"], data["b_out"]
        self.obs_mean = data["obs_mean"]
        self.obs_var = data["obs_var"]
        self.clip_obs = float(data["clip_obs"][0])
        self.max_range = float(self.meta["max_range"])
        self.n_rays = int(self.meta["n_rays"])
        self.vmax = float(self.meta["vmax"])
        self.wmax = float(self.meta["wmax"])
        self.obs_source = str(p("obs_source").value)
        self.robot_radius = float(p("robot_radius").value)
        self.ray_angles = np.linspace(0.0, 2.0 * np.pi, self.n_rays, endpoint=False)
        _b = np.array(BOXES, dtype=np.float64)
        self._bxmin = _b[:, 0] - _b[:, 2] / 2 - self.robot_radius
        self._bxmax = _b[:, 0] + _b[:, 2] / 2 + self.robot_radius
        self._bymin = _b[:, 1] - _b[:, 3] / 2 - self.robot_radius
        self._bymax = _b[:, 1] + _b[:, 3] / 2 + self.robot_radius
        self.get_logger().info(
            f"policy loaded: {self.meta['env']}  vmax={self.vmax} wmax={self.wmax} "
            f"range={self.max_range}  goal(odom)={self.goal}")

        # ---- ROS 接口 ----
        self.create_subscription(LaserScan, p("scan_topic").value, self.on_scan, 10)
        self.create_subscription(Odometry, p("odom_topic").value, self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, p("cmd_topic").value, 10)
        self.timer = self.create_timer(1.0 / self.rate, self.control)

        self.scan = None
        self.odom = None
        self.odom_count = 0
        self.t_wall0 = None
        self.last_cmd = np.zeros(3)
        self.steps = 0
        self.done = False
        self.t0 = None
        self.t_start_sim = None
        self.rows = []
        if self.log_csv:
            os.makedirs(os.path.dirname(os.path.abspath(self.log_csv)), exist_ok=True)

    # ------------------------------------------------------------------
    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg

    def on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        self.odom_count += 1

    def build_obs(self) -> np.ndarray:
        q = self.odom.pose.pose.orientation
        pos = self.odom.pose.pose.position
        yaw = yaw_from_quat(q)

        # ---- 激光（64 束，归一化到 [0,1]）----
        if self.obs_source == "map":
            # 由已知静态地图 + 里程计位姿重建"到膨胀障碍的间隙"——与训练环境完全一致的观测口径
            lidar = self._map_lidar(pos.x, pos.y, yaw)
        else:
            sc = self.scan
            ranges = np.asarray(sc.ranges, dtype=np.float64)
            n = ranges.shape[0]
            idx = np.round(np.arange(self.n_rays) * (2.0 * np.pi / self.n_rays)
                           / sc.angle_increment).astype(int) % n
            r = ranges[idx]
            r = np.where(np.isfinite(r), r, self.max_range)
            r = np.clip(r, 0.0, self.max_range)
            lidar = r / self.max_range

        # ---- 目标点：odom 系 → 机体系 ----
        dx = self.goal[0] - pos.x
        dy = self.goal[1] - pos.y
        gx = (math.cos(yaw) * dx + math.sin(yaw) * dy) / self.max_range
        gy = (-math.sin(yaw) * dx + math.cos(yaw) * dy) / self.max_range

        # ---- 速度：用上一条指令（与训练一致） ----
        vel = self.last_cmd / np.array([self.vmax, self.vmax, self.wmax])
        return np.concatenate([lidar, [gx, gy], vel]).astype(np.float32)

    def _map_lidar(self, x: float, y: float, yaw: float) -> np.ndarray:
        """用静态地图几何做 64 束射线-AABB（矩形按机器人半径膨胀），返回归一化距离。"""
        ang = self.ray_angles + yaw
        dirs = np.stack([np.cos(ang), np.sin(ang)], axis=1)
        d_safe = np.where(np.abs(dirs) < 1e-12, 1e-12, dirs)
        inv = 1.0 / d_safe
        tx1 = (self._bxmin[None, :] - x) * inv[:, 0:1]
        tx2 = (self._bxmax[None, :] - x) * inv[:, 0:1]
        ty1 = (self._bymin[None, :] - y) * inv[:, 1:2]
        ty2 = (self._bymax[None, :] - y) * inv[:, 1:2]
        tminx, tmaxx = np.minimum(tx1, tx2), np.maximum(tx1, tx2)
        tminy, tmaxy = np.minimum(ty1, ty2), np.maximum(ty1, ty2)
        tmin = np.maximum(tminx, tminy)
        tmax = np.minimum(tmaxx, tmaxy)
        valid = tmax >= np.maximum(tmin, 0.0)
        t_hit = np.where(valid, np.maximum(tmin, 0.0), np.inf)
        mt = np.min(t_hit, axis=1)
        return (np.minimum(mt, self.max_range) / self.max_range).astype(np.float32)

    def forward(self, obs: np.ndarray) -> np.ndarray:
        nobs = np.clip((obs - self.obs_mean) / np.sqrt(self.obs_var + 1e-8),
                       -self.clip_obs, self.clip_obs)
        h = np.tanh(nobs @ self.w0.T + self.b0)
        h = np.tanh(h @ self.w2.T + self.b2)
        return np.clip(h @ self.w_out.T + self.b_out, -1.0, 1.0)

    # ------------------------------------------------------------------
    def control(self) -> None:
        if self.done:
            return
        # ★墙钟兜底放在最前：odom 未到/时间戳冻结时也要能结束（否则整个批处理会卡住）
        if self.t_wall0 is None:
            self.t_wall0 = time.time()
        if time.time() - self.t_wall0 >= self.wall_timeout:
            self.get_logger().warn(
                f"墙钟超时 {self.wall_timeout:.0f}s（已收到 odom={self.odom is not None}），"
                f"按 timeout 结束")
            self.finish("timeout", 0.0)
            return
        if self.odom is None:
            return
        if self.odom_count < 15:      # 等 odom 稳定（跳过未初始化的全零位姿）
            return
        if self.obs_source != "map" and self.scan is None:
            return
        if self.t0 is None:
            self.t0 = self.get_clock().now()
            self.get_logger().info("PPO 控制循环开始")

        pos = self.odom.pose.pose.position
        yaw = yaw_from_quat(self.odom.pose.pose.orientation)
        dist = float(np.hypot(self.goal[0] - pos.x, self.goal[1] - pos.y))

        obs = self.build_obs()
        action = self.forward(obs)
        cmd = Twist()
        cmd.linear.x = float(action[0] * self.vmax)
        cmd.linear.y = float(action[1] * self.vmax)
        cmd.angular.z = float(action[2] * self.wmax)
        self.cmd_pub.publish(cmd)
        self.last_cmd = np.array([cmd.linear.x, cmd.linear.y, cmd.angular.z])

        lidar_min = float(np.min(obs[:self.n_rays])) * self.max_range
        stamp = self.odom.header.stamp
        t_sim = stamp.sec + stamp.nanosec * 1e-9
        if self.t_start_sim is None:
            self.t_start_sim = t_sim
        self.rows.append([f"{t_sim:.3f}", f"{pos.x:.4f}", f"{pos.y:.4f}", f"{yaw:.4f}",
                          f"{cmd.linear.x:.4f}", f"{cmd.linear.y:.4f}", f"{cmd.angular.z:.4f}",
                          f"{lidar_min:.4f}", f"{dist:.4f}"])
        self.steps += 1

        # 用**仿真时间**判定超时（与 RTF 无关，保证与 DWB 同口径）
        elapsed_sim = t_sim - self.t_start_sim
        if dist < self.goal_radius:
            self.finish("success", dist)
        elif elapsed_sim >= self.max_steps * 0.1:
            self.finish("timeout", dist)

    def finish(self, result: str, dist: float) -> None:
        self.done = True
        self.cmd_pub.publish(Twist())     # 停车
        if self.log_csv and self.rows:
            with open(self.log_csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t_sim", "x", "y", "yaw", "vx_cmd", "vy_cmd", "w_cmd",
                            "min_lidar_range", "dist_to_goal"])
                w.writerows(self.rows)
        if self.status_file:
            os.makedirs(os.path.dirname(os.path.abspath(self.status_file)), exist_ok=True)
            with open(self.status_file, "w") as f:
                json.dump({
                    "result": result, "steps": self.steps,
                    "final_dist_to_goal": round(dist, 4),
                    "final_x": float(self.rows[-1][1]) if self.rows else None,
                    "final_y": float(self.rows[-1][2]) if self.rows else None,
                }, f)
        self.get_logger().info(f"结束：{result}  步数={self.steps}  终点距离={dist:.3f} m")


def main():
    rclpy.init()
    node = PpoNavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001
        node.get_logger().warn(f"spin 退出：{exc}")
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

