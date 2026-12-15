#!/usr/bin/env python3
# 按住才走的键盘遥控 + 雷达防撞（用未滤波的 /scan_raw，/scan 看不见车尾）。
# 按住: w 前进  s 后退  a 左转  d 右转  q 左平移  e 右平移；空格 立即停；Ctrl-C / Esc 退出
import sys, os, select, math, signal, termios, tty, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty

LIN, LIN_Y, ANG = 0.15, 0.12, 0.45   # m/s, m/s, rad/s
STOP_DIST = 0.35                      # m，行驶方向锥形范围内有 3 个点比这近就停
RELEASE = 0.30                        # s，多久没收到按键就当作松手
# 雷达坐标系里的方向中心角（雷达装反 180°）：车尾=0°，车右=+90°，车头=±180°，车左=-90°
DIRS = {'w': (180.0, 60.0), 's': (0.0, 60.0), 'q': (-90.0, 50.0), 'e': (90.0, 50.0)}
NAMES = {'w': 'FORWARD', 's': 'BACK', 'a': 'TURN LEFT', 'd': 'TURN RIGHT',
         'q': 'STRAFE LEFT', 'e': 'STRAFE RIGHT'}
HELP = 'STOP  hold w/s/a/d, space=stop, Ctrl-C=quit'

class Teleop(Node):
    def __init__(self):
        super().__init__('teleop_safe')
        self.pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.hb = self.create_publisher(Empty, 'teleop_heartbeat', 10)
        self.scan = None
        self.scan_time = 0.0
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, m):
        self.scan = m
        self.scan_time = time.time()

    def nearest(self, center, half):
        """行驶方向锥形范围内的最近距离和近点数；雷达超过 1 秒没数据返回 None"""
        m = self.scan
        if m is None or time.time() - self.scan_time > 1.0:
            return None
        best, close = float('inf'), 0
        for i, d in enumerate(m.ranges):
            if d != d or d == float('inf'):
                continue
            a = math.degrees(m.angle_min + i * m.angle_increment)
            if abs((a - center + 180.0) % 360.0 - 180.0) > half:
                continue
            if d == 0.0 or d < STOP_DIST:
                close += 1
            if d == 0.0:
                best = 0.0
            elif d >= m.range_min:
                best = min(best, d)
        return best, close

def bye(*_):
    raise KeyboardInterrupt

def main():
    rclpy.init()
    node = Teleop()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, bye)
    tty.setraw(fd)
    key, last_key = None, 0.0
    zero = Twist()
    try:
        while rclpy.ok():
            # 每一轮把积压的按键一次读完，只看最后一个，这样松手后不会被积压的键拖着走
            k = ''
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r:
                chunk = os.read(fd, 256)
                k = chunk[-1:].decode('utf-8', 'replace')
            now = time.time()
            if k in DIRS or k in ('a', 'd'):
                key, last_key = k, now
            elif k in (' ', '\r', '\n'):
                key = None
            elif k in ('\x03', '\x1b'):
                break
            if key is not None and now - last_key > RELEASE:
                key = None
            twist, status = Twist(), HELP
            if key is not None:
                if key == 'a':
                    twist.angular.z = ANG
                    status = NAMES[key]
                elif key == 'd':
                    twist.angular.z = -ANG
                    status = NAMES[key]
                else:
                    near = node.nearest(*DIRS[key])
                    if near is None:
                        status = '!! NO LIDAR DATA - BLOCKED'
                    elif near[1] >= 3:
                        status = '!! OBSTACLE %.2f m - BLOCKED (space=stop)' % near[0]
                    else:
                        if key == 'w':
                            twist.linear.x = LIN
                        elif key == 's':
                            twist.linear.x = -LIN
                        elif key == 'q':
                            twist.linear.y = LIN_Y
                        else:
                            twist.linear.y = -LIN_Y
                        status = '%s   nearest obstacle %.2f m' % (NAMES[key], near[0])
            node.pub.publish(twist)
            node.hb.publish(Empty())
            sys.stdout.write('\r%-62s' % status)
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        for _ in range(3):
            node.pub.publish(zero)
            time.sleep(0.05)
        print('\rSTOPPED - motors off.%45s' % '')
        rclpy.shutdown()

if __name__ == '__main__':
    main()
