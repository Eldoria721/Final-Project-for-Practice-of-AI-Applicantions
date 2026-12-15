#!/usr/bin/env python3
# 记录 /odom 轨迹: 时间戳, x, y, yaw, 累计行驶距离(m)。用法: track_odom.py <输出csv>
import rclpy, math, sys
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry

def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

out = open(sys.argv[1], 'a', 1)
out.write('# stamp,x,y,yaw,cum_dist_m\n')
rclpy.init()
n = rclpy.create_node('odom_tracker')
st = {'last': None, 'dist': 0.0}

def cb(m):
    p = m.pose.pose.position
    if st['last'] is not None:
        d = math.hypot(p.x - st['last'][0], p.y - st['last'][1])
        if d < 0.3:
            st['dist'] += d
    st['last'] = (p.x, p.y)
    out.write('%.3f,%.4f,%.4f,%.4f,%.3f\n' % (
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y,
        yaw_of(m.pose.pose.orientation), st['dist']))

n.create_subscription(Odometry, 'odom', cb, qos_profile_sensor_data)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
