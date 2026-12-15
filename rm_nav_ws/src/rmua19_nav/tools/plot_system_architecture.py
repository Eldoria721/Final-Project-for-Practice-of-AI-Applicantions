#!/usr/bin/env python3
"""绘制 RMUA19 仿真自主导航系统的技术架构图（开题报告用）。

用法: python3 plot_system_architecture.py --out /tmp/system_architecture.png
"""

import argparse

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

plt.rcParams['font.sans-serif'] = ['Noto Sans CJK HK', 'Noto Sans CJK SC',
                                   'Noto Sans CJK JP', 'AR PL UMing CN',
                                   'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

GZ_COLOR = '#dbeafe'
ROS_COLOR = '#dcfce7'
NAV_COLOR = '#fef3c7'
EDGE = '#334155'


def box(ax, x, y, w, h, text, color, fontsize=9.5, weight='normal'):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.6,rounding_size=1.2',
                                linewidth=1.4, edgecolor=EDGE, facecolor=color))
    ax.text(x + w / 2.0, y + h / 2.0, text, ha='center', va='center',
            fontsize=fontsize, weight=weight, linespacing=1.5)


def arrow(ax, p1, p2, text='', color=EDGE, style='-|>', ls='-', rad=0.0,
          fontsize=8.5, dx=0.0, dy=0.0):
    ax.add_patch(FancyArrowPatch(p1, p2, arrowstyle=style, mutation_scale=14,
                                 linewidth=1.4, color=color, linestyle=ls,
                                 connectionstyle='arc3,rad=%.2f' % rad))
    if text:
        ax.text((p1[0] + p2[0]) / 2.0 + dx, (p1[1] + p2[1]) / 2.0 + dy, text,
                ha='center', va='center', fontsize=fontsize, color='#0f172a',
                bbox=dict(boxstyle='round,pad=0.22', fc='white', ec='none', alpha=0.9))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/system_architecture.png')
    args = ap.parse_args()

    fig, ax = plt.subplots(figsize=(14, 9))
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    ax.axis('off')

    ax.text(50, 97, 'RMUA19 仿真自主导航系统架构（Gazebo → LiDAR → AMCL → Nav2 → 底盘）',
            ha='center', va='center', fontsize=14, weight='bold')

    # ---------- Gazebo / Ignition 域 ----------
    ax.add_patch(FancyBboxPatch((2, 62), 96, 30, boxstyle='round,pad=0.8,rounding_size=1.5',
                                linewidth=1.2, edgecolor='#1d4ed8', facecolor='#f8fbff',
                                linestyle='--'))
    ax.text(4.5, 89.5, 'Ignition Gazebo Fortress 6.18（server 进程，ogre2 渲染）',
            fontsize=10, weight='bold', color='#1d4ed8')

    box(ax, 6, 76, 40, 10,
        '世界模型 rmua19_world.sdf\n8.4 × 5.4 m 场地｜4 面围墙｜7 个 0.4 m 木箱',
        GZ_COLOR)
    box(ax, 54, 76, 40, 10,
        '机器人模型 red_standard_robot1\nMecanumDrive2 麦轮底盘｜rplidar_a2(gpu_lidar)\n'
        'gimbal 云台｜工业相机',
        GZ_COLOR)
    box(ax, 6, 64.5, 88, 8,
        'Sensors 系统：激光扫描 400 线 @10 Hz，量程 0.15–12 m，测距噪声 σ=0.01 m',
        '#eef2ff', fontsize=9)

    arrow(ax, (46, 81), (54, 81), '同一世界内\n物理耦合', dy=3.2, fontsize=8)

    # ---------- 桥接层 ----------
    box(ax, 20, 52, 60, 8,
        'ros_gz_bridge（GZ ⇄ ROS 消息桥）\n/clock：Clock ｜ scan：LaserScan（GZ→ROS）',
        '#e2e8f0')
    arrow(ax, (50, 64.5), (50, 60), 'ignition-transport', dx=13)

    # ---------- ROS 2 域 ----------
    ax.add_patch(FancyBboxPatch((2, 4), 96, 45, boxstyle='round,pad=0.8,rounding_size=1.5',
                                linewidth=1.2, edgecolor='#15803d', facecolor='#fafefb',
                                linestyle='--'))
    ax.text(4.5, 47, 'ROS 2 Humble（use_sim_time = true）', fontsize=10,
            weight='bold', color='#15803d')

    box(ax, 6, 36, 38, 9,
        'rmua19_robot_base（rmoss_gz_base）\n里程计 30 Hz：/robot_base/odom\n'
        '发布 tf：odom → base_link｜订阅 .../cmd_vel',
        ROS_COLOR)
    box(ax, 56, 36, 38, 9,
        'AMCL 激光定位（nav2_amcl）\n粒子滤波 500–2000 粒子\n'
        '发布 tf：map → odom｜输出 /amcl_pose',
        ROS_COLOR)
    arrow(ax, (44, 40.5), (56, 40.5), 'odom + scan', dy=2.6, fontsize=8)

    box(ax, 6, 22, 38, 9,
        '全局规划 NavFn（planner_server）\n8.4 × 5.4 m 代价地图 @0.05 m\n输出 /plan（map 系）',
        NAV_COLOR)
    box(ax, 56, 22, 38, 9,
        '局部控制 DWB（controller_server）\n20 Hz，max 0.8 m/s / 1.8 rad/s\n'
        '输出 cmd_vel',
        NAV_COLOR)
    arrow(ax, (25, 36), (25, 31), '', dy=0)
    arrow(ax, (75, 36), (75, 31), '', dy=0)
    arrow(ax, (44, 26.5), (56, 26.5), '路径跟踪', dy=2.6, fontsize=8)

    box(ax, 20, 9, 60, 9,
        '行为树 bt_navigator + 恢复行为 behavior_server\n'
        'NavigateToPose 动作接口 ｜ 目标点由 RViz2「2D Goal Pose」给出',
        '#f5e6ff')
    arrow(ax, (25, 22), (35, 18), '', rad=-0.15)
    arrow(ax, (75, 22), (65, 18), '', rad=0.15)

    # cmd_vel 回环（ROS → 底盘）
    arrow(ax, (94, 26.5), (97, 26.5), '', color='#b91c1c')
    arrow(ax, (97, 26.5), (97, 71), '', color='#b91c1c')
    arrow(ax, (97, 71), (84, 71), '', color='#b91c1c')
    ax.text(98.6, 49, 'cmd_vel\n→ ign-transport\n→ 麦轮底盘', ha='center', va='center',
            fontsize=8.5, color='#b91c1c', rotation=90,
            bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='none'))

    # 坐标系链说明
    ax.text(50, 1.0,
            '坐标系链：map —(AMCL 定位)— odom —(里程计 30 Hz)— base_link —(static tf 0.155, 0, 0.1)— 雷达系',
            ha='center', va='center', fontsize=10, weight='bold', color='#7c2d12')

    fig.tight_layout()
    fig.savefig(args.out, dpi=140)
    print('saved %s' % args.out)


if __name__ == '__main__':
    main()
