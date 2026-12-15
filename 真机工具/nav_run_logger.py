#!/usr/bin/env python3
# 真机导航实验：发一个 NavigateToPose 目标，等结果，自动往 CSV 追加一行数据，并把本次轨迹另存。
# 放在车的容器里运行（先 source ROS 2 环境）。【尚未在真机上实测，首次使用先加 --dry 空跑验证】
# 用法:
#   python3 nav_run_logger.py --layout open --run 1 --goal 4.0 -3.0 --csv /home/ubuntu/maps/nav_runs.csv
#   可选: --goal-yaw 1.57 (弧度, 默认朝行进方向)  --timeout 120 (秒)  --dry (只检查环境, 不发目标)
# 成功口径（与报告 4.4 节一致）: 动作返回 SUCCEEDED 且 终点误差 < 0.30 m
import argparse, csv, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus as ActionGoalStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import tf2_ros

FIELDS = ['layout', 'run', 'time', 'goal_x', 'goal_y', 'result', 'final_x', 'final_y', 'yaw_deg',
          'distance_error_m', 'time_s', 'path_m', 'min_scan_m', 'success']


def yaw_from(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Runner(Node):
    def __init__(self, scan_topic='scan_raw'):
        super().__init__('nav_run_logger')
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.odom_last, self.path = None, 0.0
        self.min_scan, self.scan_cnt = float('inf'), 0
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def on_odom(self, m):
        p = m.pose.pose.position
        if self.odom_last is not None:
            d = math.hypot(p.x - self.odom_last[0], p.y - self.odom_last[1])
            if d < 0.3:                      # 跳变不计入路径长度
                self.path += d
        self.odom_last = (p.x, p.y)

    def on_scan(self, m):
        best = float('inf')
        rmin = m.range_min if m.range_min > 0.0 else 0.05
        rmax = m.range_max if m.range_max > 0.0 else 100.0
        for d in m.ranges:
            if not math.isfinite(d) or d < rmin or d > rmax:
                continue
            best = min(best, d)
        self.min_scan, self.scan_cnt = min(self.min_scan, best), self.scan_cnt + 1

    def pose(self):
        """map 坐标系下的车位姿 (x, y, yaw)，取不到返回 None"""
        try:
            t = self.buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
            return t.translation.x, t.translation.y, yaw_from(t.rotation)
        except Exception:
            return None

    def spin_until(self, cond, timeout, every=None):
        t0 = time.time()
        while rclpy.ok() and not cond():
            rclpy.spin_once(self, timeout_sec=0.1)
            if every:
                every()
            if time.time() - t0 > timeout:
                return False
        return True


def main():
    sys.stdout.reconfigure(encoding='utf-8', line_buffering=True)
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', required=True)
    ap.add_argument('--run', required=True)
    ap.add_argument('--goal', nargs=2, type=float, metavar=('X', 'Y'), required=True)
    ap.add_argument('--goal-yaw', type=float, default=None)
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--csv', default='/home/ubuntu/maps/nav_runs.csv')
    ap.add_argument('--traj-dir', default='/home/ubuntu/maps/nav_traj')
    ap.add_argument('--scan-topic', default='scan_raw', help='默认 scan_raw（360°）；若不可用改 --scan-topic scan')
    ap.add_argument('--dry', action='store_true')
    a = ap.parse_args()

    rclpy.init()
    n = Runner(scan_topic=a.scan_topic)
    try:
        # 1) 环境检查
        ok = n.spin_until(lambda: n.pose() is not None, 8.0)
        start = n.pose()
        print('定位(map→base_footprint):', 'OK ' + ('x=%.2f y=%.2f yaw=%.0f°' % (start[0], start[1], math.degrees(start[2]))) if ok else '8 秒内取不到（Nav2 没起来或还没给初始位姿）')
        n.spin_until(lambda: False, 2.0)
        print('雷达 /%s: %d 帧, 最近 %.2f m' % (a.scan_topic.lstrip('/'), n.scan_cnt, n.min_scan if n.min_scan != float('inf') else -1))
        if not ok:
            return 2
        if not n.client.wait_for_server(timeout_sec=8.0):
            print('navigate_to_pose 动作服务不可用: 请先起 navigation.launch.py 并确认生命周期节点已激活')
            return 2
        print('navigate_to_pose 动作服务: OK')
        gx, gy = a.goal
        gyaw = a.goal_yaw if a.goal_yaw is not None else math.atan2(gy - start[1], gx - start[0])
        print('目标: x=%.2f y=%.2f yaw=%.0f°  直线距离 %.2f m' % (gx, gy, math.degrees(gyaw), math.hypot(gx - start[0], gy - start[1])))
        if a.dry:
            print('--dry: 检查完毕，不发目标')
            return 0

        # 2) 发目标
        n.path, n.min_scan, n.odom_last = 0.0, float('inf'), None
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = n.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y, g.pose.pose.position.z = gx, gy, 0.0
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(gyaw / 2.0), math.cos(gyaw / 2.0)
        t0 = time.time()
        gh_future = n.client.send_goal_async(g)
        if not n.spin_until(lambda: gh_future.done(), 15.0):
            print('目标未被接收（15 秒无响应）')
            return 3
        gh = gh_future.result()
        if not gh.accepted:
            print('目标被拒绝')
            return 3
        print('目标已接收，导航中…')

        os.makedirs(a.traj_dir, exist_ok=True)
        last_log = [0.0]
        res_future = gh.get_result_async()
        with open(os.path.join(a.traj_dir, 'traj_%s_r%s.csv' % (a.layout, a.run)), 'w', 1) as traj:
            traj.write('t,x,y,yaw\n')

            def log_pose():
                if time.time() - last_log[0] >= 0.2:
                    p = n.pose()
                    if p:
                        traj.write('%.2f,%.3f,%.3f,%.3f\n' % (time.time() - t0, p[0], p[1], p[2]))
                    last_log[0] = time.time()

            finished = n.spin_until(lambda: res_future.done(), a.timeout, every=log_pose)
            if not finished:
                print('超时（%.0f 秒），取消目标' % a.timeout)
                gh.cancel_goal_async()
                n.spin_until(lambda: res_future.done(), 10.0, every=log_pose)

        # 3) 记录
        status = res_future.result().status if res_future.done() else None
        result = {ActionGoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', ActionGoalStatus.STATUS_CANCELED: 'CANCELED',
                  ActionGoalStatus.STATUS_ABORTED: 'ABORTED'}.get(status, 'UNKNOWN(%s)' % status)
        end = n.pose()
        err = math.hypot(end[0] - gx, end[1] - gy) if end else float('nan')
        success = (result == 'SUCCEEDED') and (not math.isnan(err)) and err < 0.30
        row = [a.layout, a.run, time.strftime('%Y-%m-%d %H:%M:%S'), '%.3f' % gx, '%.3f' % gy, result,
               '%.3f' % end[0] if end else '', '%.3f' % end[1] if end else '', '%.1f' % math.degrees(end[2]) if end else '',
               '%.3f' % err if not math.isnan(err) else '', '%.1f' % (time.time() - t0), '%.2f' % n.path,
               '%.3f' % n.min_scan if n.min_scan != float('inf') else '', '1' if success else '0']
        new = not os.path.exists(a.csv)
        with open(a.csv, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(FIELDS)
            w.writerow(row)
        print('结果: %s  终点误差 %.3f m  用时 %.1f s  路径 %.2f m  最近障碍 %s m  → 判定%s' % (
            result, err, time.time() - t0, n.path, ('%.2f' % n.min_scan) if n.min_scan != float('inf') else '无数据', '成功' if success else '未成功'))
        print('已追加:', a.csv)
        return 0 if success else 1
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
