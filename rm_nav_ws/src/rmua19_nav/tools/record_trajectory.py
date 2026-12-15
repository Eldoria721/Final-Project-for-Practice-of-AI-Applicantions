#!/usr/bin/env python3
"""记录机器人轨迹（AMCL 定位结果 + 里程计）到 CSV，供 plot_trajectory.py 画图。

用法:
  python3 record_trajectory.py --out /tmp/traj.csv --duration 180
  # 另一个终端发目标点，本脚本会把整段轨迹记下来

CSV 列: sim_time, src(map|odom), x, y, yaw
"""

import argparse
import csv
import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TrajectoryRecorder(Node):

    def __init__(self, out_path, min_step=0.02):
        super().__init__('trajectory_recorder')
        self.min_step = min_step
        self.last = {}
        self.rows = []
        self.f = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.f)
        self.writer.writerow(['sim_time', 'src', 'x', 'y', 'yaw'])
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.pose_cb, 10)
        self.create_subscription(Odometry, '/red_standard_robot1/robot_base/odom',
                                 self.odom_cb, 10)
        self.get_logger().info('recording -> %s' % out_path)

    def _write(self, src, stamp, x, y, yaw):
        prev = self.last.get(src)
        if prev is not None and math.hypot(x - prev[0], y - prev[1]) < self.min_step:
            return
        self.last[src] = (x, y)
        t = stamp.sec + stamp.nanosec * 1e-9
        self.rows.append((t, src, x, y, yaw))
        self.writer.writerow(['%.3f' % t, src, '%.4f' % x, '%.4f' % y, '%.4f' % yaw])
        self.f.flush()

    def pose_cb(self, msg):
        p = msg.pose.pose
        self._write('map', msg.header.stamp, p.position.x, p.position.y,
                    yaw_from_quat(p.orientation))

    def odom_cb(self, msg):
        p = msg.pose.pose
        self._write('odom', msg.header.stamp, p.position.x, p.position.y,
                    yaw_from_quat(p.orientation))

    def close(self):
        self.f.close()
        self.get_logger().info('recorded %d rows' % len(self.rows))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='/tmp/traj.csv')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='记录时长(s)，<=0 表示一直记录到 Ctrl-C')
    args = parser.parse_args()

    rclpy.init()
    node = TrajectoryRecorder(args.out)
    try:
        if args.duration > 0:
            end = node.get_clock().now().nanoseconds + int(args.duration * 1e9)
            while rclpy.ok() and node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(node, timeout_sec=0.2)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
