#!/usr/bin/env python3
# 遥控窗口意外关闭时自动刹车：超过 0.6 秒收不到遥控心跳，就向底盘连发 2 秒的停止指令。
import rclpy, time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty
from geometry_msgs.msg import Twist
rclpy.init()
n = rclpy.create_node('teleop_watchdog')
pub = n.create_publisher(Twist, 'controller/cmd_vel', 1)
st = {'last': None, 'lost': None}
def hb(_):
    st['last'] = time.time()
n.create_subscription(Empty, 'teleop_heartbeat', hb, qos_profile_sensor_data)
zero = Twist()
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.05)
    now = time.time()
    if st['last'] is None:
        continue
    if now - st['last'] > 0.6:
        if st['lost'] is None:
            st['lost'] = now
            n.get_logger().warn('teleop heartbeat lost -> sending stop')
        if now - st['lost'] < 2.0:
            pub.publish(zero)
    else:
        st['lost'] = None
