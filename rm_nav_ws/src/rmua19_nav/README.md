# RMUA19 仿真自主导航实验（开题可行性先导实验）

> 目标：在 Gazebo 仿真中让 RoboMaster 标准机器人完成一次 **从 A 点自主导航到 B 点**，
> 打通 `Gazebo → RoboMaster 模型 → LiDAR → AMCL 定位 → Nav2 规划控制 → 到达目标` 全链路。
> 本目录（`rmua19_nav`）是基于 RoboMaster-OSS 的 `rmua19_gazebo_simulator` 做的导航验证包。

---

## 1. 结论（先导实验结论）

| 环节 | 验证方式 | 结果 |
|---|---|---|
| Gazebo 仿真 | `ign gazebo` 加载 `rmua19_world.sdf`（8.4×5.4m 场地 + 4 围墙 + 7 木箱） | ✅ 正常 |
| 机器人模型 | `ign model --list` | ✅ `red_standard_robot1`（含 MecanumDrive2 底盘） |
| LiDAR | `ros2 topic hz /red_standard_robot1/rplidar_a2/scan` | ✅ ~9.97 Hz，frame=`red_standard_robot1/front_rplidar_a2/front_rplidar_a2`，量程 12 m |
| 里程计 / TF | `view_frames` | ✅ `odom → base_link` @30.2 Hz（`rmoss_gz_base/odometry_publisher`） |
| 底盘执行 | 发 `cmd_vel=0.3 m/s` 5s | ✅ 里程计 x: -3.500 → -1.761（移动 1.74 m，直行无侧偏） |
| AMCL 定位 | `ros2 topic echo /amcl_pose` | ✅ 初始 (-3.500, -2.000)，与真值一致（误差 <1e-3） |
| Nav2 全局规划 | `ros2 topic echo /plan` | ✅ 输出 `map` 系全局路径，可绕开 7 个障碍 |
| Nav2 局部控制 | DWB → `/red_standard_robot1/cmd_vel` | ✅ 机器人自主移动 |
| 到达目标 | `NavigateToPose` action 结果 | ✅ **`Goal finished with status: SUCCEEDED`**（A(-3.5,-2) → B(3.5,2)，全程约 8.2 m） |
| 6 个 Nav2 生命周期节点 | `ros2 lifecycle get` | ✅ map_server / amcl / controller_server / planner_server / behavior_server / bt_navigator 全部 `active` |

> 结论：**RMOSS(RMUA19) + LiDAR + AMCL + Nav2 的组合在本机可以跑通**，
> 与公开的 `rm_navigation2_demos` 结论一致；开题中"技术路线可行"这一节有据可依。

---

## 2. 系统结构

```
                 ┌──────────────────────── Ignition Gazebo (Fortress, ign 6.18) ───────────────────────┐
                 │  rmua19_world.sdf  : 场地 8.4 x 5.4 m, 4 面围墙, 7 个 0.4m 高木箱                     │
Gazebo ──────────┤  red_standard_robot1: MecanumDrive2 底盘 + rplidar_a2(gpu_lidar) + 工业相机           │
                 │  Sensors 系统渲染激光扫描                                                             │
                 └───────┬───────────────────────────────┬──────────────────────────────────────────────┘
                         │ ign topic .../scan            │ /clock
                ros_gz_bridge (GZ→ROS)            ros_gz_bridge (GZ→ROS)
                         ▼                               ▼
   /red_standard_robot1/rplidar_a2/scan            /clock (use_sim_time)
                         │                               │
                         │                               ▼
                         │                     rmua19_robot_base  ──► /tf: odom → base_link @30Hz
                         │                                            /red_standard_robot1/robot_base/odom
                         │                                            ← /red_standard_robot1/cmd_vel
                         ▼
   static tf: base_link → red_standard_robot1/front_rplidar_a2/front_rplidar_a2  (x=0.155, z=0.1，与 SDF 一致)
                         ▼
   ┌──────────── Nav2 ────────────┐
   │ map_server (静态地图)         │   maps/rmua19_field.yaml|pgm
   │ amcl (激光定位)               │   map → odom
   │ planner_server (NavFn)        │   /plan（全局路径，map 系）
   │ controller_server (DWB)       │   → /red_standard_robot1/cmd_vel
   │ behavior_server / bt_navigator│   NavigateToPose action
   └──────────────────────────────┘
```

**坐标系链**：`map --(AMCL)--> odom --(odometry_publisher)--> base_link --(static tf)--> 雷达系`

**话题对接表**

| 方向 | 话题 | 类型 |
|---|---|---|
| Gazebo → ROS | `/red_standard_robot1/rplidar_a2/scan` | `sensor_msgs/LaserScan` |
| Gazebo → ROS | `/clock` | `rosgraph_msgs/Clock` |
| ROS → Gazebo | `/red_standard_robot1/cmd_vel` | `geometry_msgs/Twist` |
| 机器人 → ROS | `/red_standard_robot1/robot_base/odom`、`/tf` | `nav_msgs/Odometry`、`tf2_msgs/TFMessage` |
| Nav2 → ROS | `/map`、`/amcl_pose`、`/plan`、`/particle_cloud`、`/goal_pose` | 标准 nav2 接口 |

---

## 3. 一键复现（3 个终端）

```bash
cd ~/rm_nav_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select rmua19_nav
source install/setup.bash
```

**终端 1 —— 仿真**（默认 headless；要看 3D 画面加 `gui:=true`）

```bash
ros2 launch rmua19_nav sim.launch.py gui:=true
# 若不想让 GUI 与传感器渲染同进程（更稳）：
#   ros2 launch rmua19_nav sim.launch.py           # server-only
#   ign gazebo -g                                  # 另开终端，GUI 单独进程连上去
```

**终端 2 —— 定位 + 导航 + RViz**

```bash
ros2 launch rmua19_nav navigation.launch.py
# 地图/初始位姿可换：map:=<yaml> initial_x:=-3.5 initial_y:=-2.0 initial_yaw:=0.0
```

**终端 3 —— 发目标点 B（两种方式）**

```bash
# (a) 命令行
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.5, y: 2.0}, orientation: {w: 1.0}}}}"

# (b) 在 RViz 里点工具栏 "2D Goal Pose"，在地图上点 B 点并拖出朝向（截图用这个）
```

**可选：记录轨迹并出图（报告配图）**

```bash
python3 src/rmua19_nav/tools/record_trajectory.py --out /tmp/traj.csv --duration 200 &
python3 src/rmua19_nav/tools/plot_trajectory.py --csv /tmp/traj.csv \
    --out ~/rm_nav_ws/nav_demo_screenshots/trajectory_A_to_B.png \
    --start -3.5 -2.0 --goal 3.5 2.0
```

**可选：SLAM 建图路线（若不想用几何生成的地图）**

```bash
ros2 launch rmua19_nav slam.launch.py            # slam_toolbox async 建图
# 遥控小车走一圈后保存地图：
ros2 run nav2_map_server map_saver_cli -f src/rmua19_nav/maps/rmua19_field_slam
```

---

## 4. 复现路上踩到的 4 个坑（对开题"风险与对策"有用）

> 这 4 个问题在原版 `rmua19_gazebo_simulator` 的 launch 里都存在，
> 表现为"仿真看起来起来了，但没有雷达/没有 tf/slam 报 No tf data received"，很容易误判成算法问题。

1. **world 加载竞态 → 机器人根本没进场**
   `gz_sim.launch.py` 会先等 GUI 把 world 传过来再加载；而 `create`（spawn）几乎同时执行，
   结果机器人被随后加载的 world 覆盖掉。`ign model --list` 里只有 `rmua19_battlefield`。
   → 对策：`sim.launch.py` 用 `-r` 让 server 自己加载 world 且不暂停，并把 spawn 放到 6 s 之后。

2. **没有桥接 `/clock` → 所有 `use_sim_time` 节点时间停在 0**
   原版 `standard_robot_a_test.launch.py` 没有 `/clock` 桥（1v1 版本有）。
   时间不走 → timer 不触发 → 没有 odom/tf，`ros2 run tf2_tools view_frames` 直接报
   `"No tf data received"`。→ 对策：`sim.launch.py` 显式加 `/clock` 桥。

3. **`LightBarController` 插件导致 Gazebo 段错误（最致命）**
   该插件在 `PreUpdate` 里"先删后建"重建灯条 visual（`LightBarController.cc:219-231`），
   删除与创建请求几乎同时到达渲染线程 → ogre2 报
   `Another item already exists with name: red_standard_robot1::armor_0::light_bar_visual`
   → `SceneManager::CreateVisual` 段错误，**整台仿真崩溃（exit 139）**。
   → 对策：spawn 前把该插件从机器人 SDF 中移除（灯条颜色与导航无关），见 `sim.launch.py` 内正则替换。

4. **`gui.config` 里 `start_paused=true`**
   GUI 模式下仿真默认是暂停的（`/clock` 不动），必须点 Play 或加 `-r`。
   → 对策：`sim.launch.py` 的 `gz_args` 固定带 `-r`。

5. （附带小坑）`view_frames` 在 Humble 里输出文件名带时间戳
   (`frames_YYYY-MM-DD_HH.MM.SS.gv`)，不是固定 `frames.gv`，脚本里别写死文件名。

---

## 5. 截图清单（开题报告用，4 张）

自动截图在本机不可用（GNOME 禁止 DBus 截图、`xwd` 对 ARGB 窗口报 BadMatch、
无 `scrot/gnome-screenshot/ffmpeg`），请**手动截**（GNOME 下直接按 `PrintScreen` 存到
`~/Pictures/Screenshots/`；区域截图用 `Ctrl+Shift+PrintScreen`）：

| # | 画面 | 操作 |
|---|---|---|
| 1 | Gazebo 3D 场景 + 小车 | `ros2 launch rmua19_nav sim.launch.py gui:=true`，等 10 s 后截图（相机视角已在 `gui.config` 里调好：`6 -2 1.5 0 0.35 2.15`） |
| 2 | RViz：地图 + 机器人 + 激光 | 启动 `navigation.launch.py` 后截图（能看到 `/map`、激光点、AMCL 粒子云、机器人 footprint） |
| 3 | 设置 Goal | 在 RViz 里点工具栏 **2D Goal Pose** → 点 B 点 (3.5, 2.0) 并拖出朝向 → 立刻截图（能看到绿色目标箭头 + 蓝色全局路径 `/plan`） |
| 4 | 到达目标 | 等 `ros2 action` 打印 `Goal finished with status: SUCCEEDED`（约 30 s）后截图（机器人停在 B 点，Nav2 面板显示 succeeded） |
| 备 | 轨迹图（自动生成） | `nav_demo_screenshots/trajectory_A_to_B.png`：静态地图 + AMCL 定位轨迹 + A/B 标记 |

---

## 6. 本包文件清单

| 文件 | 作用 |
|---|---|
| `launch/sim.launch.py` | 单机仿真启动（修了上面 4 个坑；`gui:=true/false`） |
| `launch/navigation.launch.py` | map_server + AMCL + Nav2 全栈 + RViz（含 static tf、初始位姿参数） |
| `launch/slam.launch.py` | slam_toolbox 建图（可选路线，含雷达 static tf） |
| `config/nav2_params.yaml` | Nav2 参数（由 Humble 官方参数派生，16 处按本车/本场地修改） |
| `config/slam_toolbox.yaml` | slam_toolbox 参数 |
| `config/nav2.rviz` | RViz 视图（Fixed Frame=map，激光话题已改） |
| `maps/rmua19_field.yaml|pgm` | 场地静态地图（由 SDF 真实几何生成，0.05 m/px） |
| `tools/generate_map_from_world.py` | 由 `rmua19_battlefield` SDF 几何生成地图 + PNG 预览 |
| `tools/record_trajectory.py` | 记录 `/amcl_pose` + `/odom` 轨迹到 CSV |
| `tools/plot_trajectory.py` | 把轨迹画到地图上出图（报告配图） |
| `tools/plot_nav_metrics.py` | 导航过程四联图：速度 / 到目标距离 / 定位偏差 / 航向 |
| `tools/plot_field_map.py` | 场地 + 静态地图 + A/B 任务点示意图（含障碍坐标标注） |
| `tools/plot_system_architecture.py` | 系统技术架构图（中文框图） |

**开题报告素材**（实验报告、图、数据、日志、Word/PDF 版本）在
`~/rm_nav_ws/开题报告材料/`，其中 `01_先导实验报告.md|.docx|.pdf` 为完整实验报告。


> 注：地图由 SDF 几何精确生成（确定性、可复现），因此 AMCL 初始定位误差 <1e-3 m；
> 若想演示"SLAM 建图 → 保存地图 → AMCL 定位"，用第 3 节的 slam 路线即可。

