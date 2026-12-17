"""RMUA19 单机仿真启动（可指定出生位姿），用于路线 B 的同场部署实验。

与 rmua19_nav/sim.launch.py 同源（同样修了 4 个坑：world 竞态、/clock 缺失、
LightBarController 段错误、start_paused），但把出生位姿参数化，便于跑不同起点。

用法:
  ros2 launch gazebo/sim_field.launch.py x:=-3.5 y:=-2.0 yaw:=0.0
  ros2 launch gazebo/sim_field.launch.py gui:=true
"""

import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from xmacro.xmacro4sdf import XMLMacro4sdf


def generate_launch_description():
    ld = LaunchDescription()
    pkg_sim = get_package_share_directory('rmua19_gazebo_simulator')
    world_sdf_path = os.path.join(pkg_sim, 'resource', 'worlds', 'rmua19_world.sdf')
    robot_xmacro_path = os.path.join(
        pkg_sim, 'resource', 'xmacro', 'rmua19_standard_robot_a.sdf.xmacro')
    ign_config_path = os.path.join(pkg_sim, 'resource', 'ign', 'gui.config')
    robot_config = os.path.join(pkg_sim, 'config', 'base_params.yaml')
    robot_name = 'red_standard_robot1'

    for name, default in (('gui', 'false'), ('x', '-3.5'), ('y', '-2.0'),
                          ('yaw', '0.0'), ('z', '0.08')):
        ld.add_action(DeclareLaunchArgument(name, default_value=default))

    gz_args = [
        world_sdf_path,
        ' -r -v 3 --gui-config ', ign_config_path,
        PythonExpression(["' -s' if '", LaunchConfiguration('gui'), "' == 'false' else ''"]),
    ]
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    ))

    ld.add_action(Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        output='screen'))

    robot_macro = XMLMacro4sdf()
    robot_macro.set_xml_file(robot_xmacro_path)
    robot_macro.generate({'global_initial_color': 'red'})
    robot_xml = robot_macro.to_string()
    if isinstance(robot_xml, bytes):
        robot_xml = robot_xml.decode('utf-8')
    robot_xml = re.sub(
        r'\s*<plugin filename="LightBarController"[\s\S]*?</plugin>', '', robot_xml)

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-name', robot_name,
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw'),
                   '-string', robot_xml],
        output='screen')

    robot_base = Node(
        package='rmoss_gz_base', executable='rmua19_robot_base',
        namespace=robot_name,
        parameters=[robot_config, {'robot_name': robot_name}],
        output='screen')

    robot_ign_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        namespace=robot_name,
        arguments=[
            '/world/default/model/%s/link/front_rplidar_a2/sensor/front_rplidar_a2/scan'
            '@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan' % robot_name],
        remappings=[
            ('/world/default/model/%s/link/front_rplidar_a2/sensor/front_rplidar_a2/scan'
             % robot_name, 'rplidar_a2/scan')],
        output='screen')

    ld.add_action(TimerAction(period=6.0, actions=[spawn, robot_base, robot_ign_bridge]))
    return ld
