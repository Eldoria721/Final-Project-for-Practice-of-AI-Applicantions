"""SLAM 建图启动（slam_toolbox async）+ 雷达 static tf

坐标系约定（与 rmua19_nav/launch/sim.launch.py 的单机仿真一致）：
    odom  -> base_link                                        （rmoss_gz_base/odometry_publisher）
    base_link -> red_standard_robot1/front_rplidar_a2/front_rplidar_a2   （本文件 static tf，0.155 0 0.1 与 SDF 一致）
    map   -> odom                                             （slam_toolbox 发布）

用法:
  ros2 launch rmua19_nav slam.launch.py
  ros2 run nav2_map_server map_saver_cli -f ~/rm_nav_ws/src/rmua19_nav/maps/rmua19_field
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SCAN_TOPIC = '/red_standard_robot1/rplidar_a2/scan'
LASER_FRAME = 'red_standard_robot1/front_rplidar_a2/front_rplidar_a2'


def generate_launch_description():
    pkg_nav = get_package_share_directory('rmua19_nav')
    default_params = os.path.join(pkg_nav, 'config', 'slam_toolbox.yaml')

    declare_params = DeclareLaunchArgument(
        'slam_params_file', default_value=default_params,
        description='slam_toolbox 参数文件')

    return LaunchDescription([
        declare_params,

        # 雷达安装在 chassis 前方 0.155m、高 0.1m 处（见 rmua19_standard_robot_a.sdf.xmacro）
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=[
                '--x', '0.155',
                '--y', '0',
                '--z', '0.1',
                '--roll', '0',
                '--pitch', '0',
                '--yaw', '0',
                '--frame-id', 'base_link',
                '--child-frame-id', LASER_FRAME,
            ],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                LaunchConfiguration('slam_params_file'),
                {'use_sim_time': True},
            ],
            remappings=[
                ('/scan', SCAN_TOPIC),
            ],
        ),
    ])
