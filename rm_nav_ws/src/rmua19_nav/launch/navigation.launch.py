"""Nav2 自主导航（AMCL 定位 + NavFn 全局规划 + DWB 局部控制）

坐标系:
    map  --AMCL-->  odom  --rmoss_gz_base/odometry_publisher-->  base_link
    base_link  --static tf(0.155 0 0.1)-->  red_standard_robot1/front_rplidar_a2/front_rplidar_a2

默认场景: A 点 = 出生点 (-3.5, -2)，B 点由用户发 goal 决定 (示例见下)。

用法:
  ros2 launch rmua19_nav navigation.launch.py                     # 带 RViz
  ros2 launch rmua19_nav navigation.launch.py rviz:=false         # 不带 RViz
  # 另一个终端发目标点 B:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
    "{pose: {header: {frame_id: map}, pose: {position: {x: 3.5, y: 2.0}, orientation: {w: 1.0}}}}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SCAN = '/red_standard_robot1/rplidar_a2/scan'
CMD_VEL = '/red_standard_robot1/cmd_vel'
LASER_FRAME = 'red_standard_robot1/front_rplidar_a2/front_rplidar_a2'


def generate_launch_description():
    pkg_nav = get_package_share_directory('rmua19_nav')

    declare_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(pkg_nav, 'maps', 'rmua19_field.yaml'),
        description='地图 yaml')
    declare_params = DeclareLaunchArgument(
        'params_file', default_value=os.path.join(pkg_nav, 'config', 'nav2_params.yaml'),
        description='Nav2 参数文件')
    declare_rviz = DeclareLaunchArgument('rviz', default_value='true')
    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_x = DeclareLaunchArgument(
        'initial_x', default_value='-3.5', description='A 点 x（AMCL 初始位姿）')
    declare_y = DeclareLaunchArgument(
        'initial_y', default_value='-2.0', description='A 点 y（AMCL 初始位姿）')
    declare_yaw = DeclareLaunchArgument(
        'initial_yaw', default_value='0.0', description='A 点 yaw（AMCL 初始位姿）')

    params = LaunchConfiguration('params_file')
    sim_time = LaunchConfiguration('use_sim_time')

    # ---- 雷达 static tf（x=0.155, z=0.1 与 SDF 中 radar 安装位姿一致）----
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_laser',
        arguments=['--x', '0.155', '--y', '0', '--z', '0.1',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'base_link', '--child-frame-id', LASER_FRAME],
        parameters=[{'use_sim_time': sim_time}],
        output='screen')

    # ---- 地图 + AMCL ----
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params, {'use_sim_time': sim_time},
                    {'yaml_filename': LaunchConfiguration('map')}])

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params, {'use_sim_time': sim_time},
                    # 直接把 A 点作为初始位姿发给 AMCL（等价于在 RViz 点 "2D Pose Estimate"）
                    {'set_initial_pose': True},
                    {'initial_pose.x': LaunchConfiguration('initial_x')},
                    {'initial_pose.y': LaunchConfiguration('initial_y')},
                    {'initial_pose.z': 0.0},
                    {'initial_pose.yaw': LaunchConfiguration('initial_yaw')}])

    # ---- 规划/控制/恢复 ----
    # 控制器直接输出到机器人底盘话题（本实验未启用 velocity_smoother）
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params, {'use_sim_time': sim_time}],
        remappings=[('cmd_vel', CMD_VEL)])

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params, {'use_sim_time': sim_time}])

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params, {'use_sim_time': sim_time}],
        remappings=[('cmd_vel', CMD_VEL)])

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params, {'use_sim_time': sim_time}])

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{'use_sim_time': sim_time},
                    {'autostart': True},
                    {'node_names': ['map_server', 'amcl', 'controller_server',
                                    'planner_server', 'behavior_server', 'bt_navigator']}])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_nav, 'config', 'nav2.rviz')],
        parameters=[{'use_sim_time': sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        declare_map, declare_params, declare_rviz, declare_use_sim_time,
        declare_x, declare_y, declare_yaw,
        static_tf,
        map_server, amcl,
        controller_server, planner_server, behavior_server, bt_navigator,
        lifecycle_manager,
        rviz,
    ])
