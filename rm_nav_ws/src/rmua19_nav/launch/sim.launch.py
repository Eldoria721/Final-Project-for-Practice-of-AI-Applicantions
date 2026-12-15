"""RMUA19 单机仿真启动（用于导航实验）

与 rmua19_gazebo_simulator/launch/standard_robot_a_test.launch.py 的区别（修正了 3 个坑）：

1. 用 `-r` 直接由 server 加载 world 并**立即开始运行**（原版由 GUI 传 world，导致
   `create` 在 world 加载完成前执行，机器人被冲掉，仿真里根本没有车）。
2. spawn 机器人延迟 6s 执行，等 world + physics + sensors 系统就绪。
3. 增加 `/clock` 桥接（原版缺失）——没有它所有 use_sim_time=true 的节点时间永远停在 0，
   timer 不触发，表现为没有 tf、没有 odom（view_frames 报 "No tf data received"）。
4. 从机器人 SDF 中移除 `LightBarController` 插件：该插件在 PreUpdate 里"先删后建"重建
   light_bar visual（LightBarController.cc:219-231），删除与创建请求几乎同时到达渲染线程，
   ogre2 报 "Another item already exists with name: <robot>::armor_0::light_bar_visual"，
   随后在 SceneManager::CreateVisual 段错误（整台仿真崩溃）。灯条颜色与导航无关，故移除。

用法:
  ros2 launch rmua19_nav sim.launch.py              # 默认 headless(server only, 最稳)
  ros2 launch rmua19_nav sim.launch.py gui:=true    # 3D 画面（GUI 与 Sensors 同进程, 崩溃风险高）
  另开一个终端看 3D 画面: ign gazebo -g             # GUI 单独进程连到 server（推荐）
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

    declare_gui = DeclareLaunchArgument(
        'gui', default_value='false',
        description='是否在 server 进程内启动 Gazebo GUI（-s 关闭）。'
                    '注意: Ignition Fortress 里 GUI 渲染线程与 Sensors 渲染线程同进程会竞争，'
                    'spawn 机器人时可能 segfault，故默认关闭；需要看 3D 画面时用 '
                    '`ign gazebo -g` 单独起一个 GUI 进程连到 server')
    ld.add_action(declare_gui)

    # ------------------------- Gazebo (server [+ GUI]) -------------------------
    # -r : 启动后不暂停（注意 gui.config 里 start_paused=true，不加 -r 会一直暂停）
    # -s : 只在 server 进程内渲染传感器，不起 GUI（避免 GUI/Sensors 渲染线程竞争崩溃）
    gz_args = [
        world_sdf_path,
        ' -r -v 3 --gui-config ', ign_config_path,
        PythonExpression(["' -s' if '", LaunchConfiguration('gui'), "' == 'false' else ''"]),
    ]
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'),
        ),
        launch_arguments={
            'gz_args': gz_args,
        }.items(),
    )
    ld.add_action(gazebo)

    # ------------------------- /clock 桥接（关键） -------------------------
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
        output='screen',
    )
    ld.add_action(clock_bridge)

    # ------------------------- 生成机器人 -------------------------
    robot_macro = XMLMacro4sdf()
    robot_macro.set_xml_file(robot_xmacro_path)
    robot_macro.generate({'global_initial_color': 'red'})
    robot_xml = robot_macro.to_string()
    if isinstance(robot_xml, bytes):
        robot_xml = robot_xml.decode('utf-8')
    # 移除 LightBarController 插件（见文件头说明 #4），否则 spawn 时渲染线程段错误
    robot_xml = re.sub(
        r'\s*<plugin filename="LightBarController"[\s\S]*?</plugin>', '', robot_xml)

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', robot_name,
            '-x', '-3.5', '-y', '-2', '-z', '0.08',
            '-string', robot_xml,
        ],
        output='screen')

    # 机器人的 base 节点（里程计 + 底盘/云台控制）+ 雷达桥接
    robot_base = Node(
        package='rmoss_gz_base',
        executable='rmua19_robot_base',
        namespace=robot_name,
        parameters=[
            robot_config,
            {'robot_name': robot_name},
        ],
        output='screen')

    robot_ign_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        namespace=robot_name,
        arguments=[
            '/world/default/model/%s/link/front_rplidar_a2/sensor/front_rplidar_a2/scan'
            '@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan' % robot_name,
        ],
        remappings=[
            ('/world/default/model/%s/link/front_rplidar_a2/sensor/front_rplidar_a2/scan'
             % robot_name, 'rplidar_a2/scan'),
        ],
        output='screen')

    ld.add_action(TimerAction(period=6.0, actions=[spawn, robot_base, robot_ign_bridge]))

    return ld
