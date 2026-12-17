# 基于 ROS 2/Gazebo 的 RoboMaster 移动机器人自主导航与避障仿真研究

> 课程「人工智能应用实践」结题项目 ｜ 成员：刘毅彤 ｜ 指导教师：赵玉琨 ｜ 2026 年 9 月 – 12 月

本项目在 Ignition Gazebo 的 RMUA19 比赛场地里搭建“2D 激光雷达 + AMCL 定位 + Nav2 规划控制”的自主导航链路，
用统一的五项指标做量化评测，把 PPO 学习型避障策略与经典规划器放在同一场景对照，
并在结题阶段把同一套方法栈迁到幻尔 JetAuto 真机上，检验仿真结论在真机上是否成立。

项目的定位是**可复现的实验平台 + 量化的评测方法**，不是导航算法创新。

## 1. 主要结果

| 实验 | 规模 | 结果 |
|---|---|---|
| 仿真 · 重复性（固定 A→B，路径约 8.3 m） | 3 个批次共 40 次 | 成功率 100%，0 碰撞；终点误差 0.145–0.151 m；导航时间 13.23–13.58 s |
| 仿真 · PPO 策略 2D 评测 | 100 个固定随机种子 | 成功率 93%，平均最小离障 0.90 m |
| 仿真 · 五方法同场对照 | 5 种配置 × 15 次 | 经典配置成功率均不低于 93.3%（两种为 100%），PPO 为 73.3% |
| 真机 · 实验室建图（slam_toolbox，5 cm） | 1 张地图 | 12.7 m × 9.8 m，遥控行驶 26.5 m |
| 真机 · 开阔区 A→B 自主导航 | 正式 5 次 + 复位 4 次 | 5/5 成功，0 碰撞；终点误差 0.235 ± 0.003 m；导航时间 13.14 ± 0.19 s |

五方法同场对照在同一张地图、同一组障碍、同一组 5 组起终点上进行，每种配置 15 次。
下表由 `实验数据/路线B_学习型对照结果/results_gazebo/per_run.csv` 统计得到，时间、路径、离障均为 15 次运行的平均（含失败运行），与结题报告表 4 一致：

| 方法配置 | 成功率 | 碰撞率 | 平均导航时间 (s) | 平均路径长度 (m) | 平均最小离障 (m) |
|---|---|---|---|---|---|
| Nav2 / DWB（差速） | 93.3% | 6.7% | 18.91 | 8.45 | 0.218 |
| DWB-全向 | 93.3% | 6.7% | 19.76 | 8.29 | 0.239 |
| DWB-全向 + 合速度匹配 | 100% | 0% | 18.13 | 8.35 | 0.239 |
| Nav2 / MPPI（全向） | 100% | 0% | 19.04 | 8.53 | 0.326 |
| PPO（学习型） | 73.3% | 26.7% | 18.65 | 9.32 | 0.274 |

由此得到三条结论：

- **可靠性**：四个经典配置的成功率都不低于 93.3%，PPO 为 73.3%。恢复 DWB 的横移能力、对齐速度包络之后差距仍然存在，排除了“配置不公平”的解释。
- **效率**：只看成功的运行，PPO 平均 14.29 s / 11.15 m，DWB 平均 18.87 s / 8.42 m——PPO 快约 24%，但路径长约 32%。
- **安全性**：MPPI 最保守，DWB 最贴近障碍。

与仿真相比，真机的差距主要在速度。仿真平均速度约 0.62 m/s，真机受底盘限幅只有约 0.20 m/s：同样大约 13 秒，仿真走 8.3 m，真机只走 2.6 m。

<p align="center">
  <img src="实验数据/图/图10_overlay_scenarios.png" width="49%" alt="五方法同场对照的轨迹叠图">
  <img src="真机数据_20261208/nav_20261208/fig_real_nav_trajectories.png" width="30%" alt="真机开阔区 A→B 五次导航轨迹">
</p>
<p align="center">左：仿真五方法轨迹叠图　右：真机开阔区 A→B 重复 5 次的轨迹</p>

## 2. 系统结构

两侧使用同一套方法栈（AMCL 定位 + NavFn 全局规划 + DWB 局部控制），真机侧只做部署适配。

| 层 | 仿真侧 | 真机侧 |
|---|---|---|
| 平台 | Ignition Gazebo Fortress，RMUA19 标准机器人 | 幻尔 JetAuto（Jetson Nano，ROS 2 Humble 运行在 Docker 中） |
| 激光雷达 | 机器人模型上的 gpu_lidar，量程 12 m，全向 | RPLIDAR A1（0.15–12 m）；厂商角度滤波后 `/scan` 只保留车头一侧约半圈，`/scan_raw` 为未滤波数据 |
| 里程计 | `rmoss_gz_base/odometry_publisher`，约 30 Hz | 轮式里程计 + IMU，经 EKF 融合，存在漂移 |
| 定位 / 规划 / 控制 | AMCL + NavFn + DWB，参数在 `rm_nav_ws/src/rmua19_nav/config/nav2_params.yaml` | AMCL + NavFn + DWB，参数用厂商自带的 `nav2_params.yaml` |
| 速度指令 | `/red_standard_robot1/cmd_vel`（上限 0.8 m/s、1.8 rad/s） | `/cmd_vel`（底盘节点限幅 0.2 m/s、0.5 rad/s） |
| 建图 | slam_toolbox | slam_toolbox（同步模式，5 cm） |
| 目标下发 | 命令行或 RViz 的 2D Goal Pose | `真机工具/nav_run_logger.py`，同时自动记录指标与轨迹 |

![系统架构](实验数据/图/图1_系统架构.png)

## 3. 仓库结构

```text
.
├── README.md
├── sim.repos                    # 仿真第三方依赖清单，版本固定为实验时的提交
├── patches/                     # 对第三方包的 3 处必要修改（以补丁形式给出）
│   ├── rmoss_gazebo.patch                   #   里程计发布节点补上传感器数据回调
│   └── rmua19_gazebo_simulator.patch        #   开启 use_odometry / use_sim_time；1v1 launch 的里程计坐标系与 /clock 桥
├── rm_nav_ws/src/rmua19_nav/    # 自写 ROS 2 导航包（仿真侧核心代码）
│   ├── launch/                  #   sim.launch.py（仿真）、navigation.launch.py（定位+导航）、slam.launch.py（建图）
│   ├── config/                  #   nav2_params.yaml、slam_toolbox.yaml、nav2.rviz
│   ├── maps/                    #   由场地 SDF 几何生成的静态地图（0.05 m/px）
│   ├── tools/                   #   轨迹记录与出图脚本（6 个）
│   └── README.md                #   本包详细说明：先导实验结论、复现步骤、踩坑记录
├── 路线B_学习型对照/             # PPO 学习型方法：训练、评测、部署到 Gazebo（Python，单独的虚拟环境）
│   ├── env/                     #   2D 训练环境：omnidirectional_nav.py（随机圆障碍）、rmua19_field.py（RMUA19 场地）
│   ├── train_ppo.py             #   PPO 训练（--env random / field / field_real）
│   ├── evaluate.py              #   100 个固定种子的评测，输出五项指标
│   ├── verify_env.py、verify_field_env.py        #   两个环境的自检
│   ├── make_plots.py、make_report_figures.py     #   出图
│   ├── install.sh、requirements.txt              #   虚拟环境与依赖
│   └── gazebo/                  #   部署到 Gazebo，与经典规划器同场对照（说明见其中的 README.md）
│       ├── ppo_nav_node.py      #     策略推理节点
│       ├── export_policy.py     #     把训练好的策略导出为 .npz（gazebo/ 下已附三个导出好的策略）
│       ├── run_ppo_gazebo.sh、run_dwb_gazebo.sh  #     单次运行
│       ├── run_all_scenarios.sh #     批跑：场景 × 方法 × 重复
│       ├── nav2_params_holo.yaml、nav2_params_holo_matched.yaml、nav2_params_mppi.yaml   #     三种对照配置
│       ├── analyze_gazebo.py、lateral_stats.py、metrics.py、diagnose_2d_scenarios.py      #     统计与诊断
│       ├── make_holonomic_params.py、make_mppi_params.py                              #     由默认参数生成对照配置
│       └── sim_field.launch.py、dwb_driver.py、shot.py、capture_screenshots.sh         #     仿真启动、发目标、截图
├── 重复性实验/                   # 重复性实验的批跑与统计
│   ├── run_repeat_ab.sh         #   固定 A→B 重复跑 N 次
│   ├── summarize_repeat.py      #   汇总成功率、误差、时间并出图
│   └── README.md                #   实验口径、复现命令、结果与注意事项
├── repeat_exp/                  # 第二批（独立实现）的复现脚本
│   ├── run_repeat.sh            #   每轮重启仿真再跑一次
│   └── metrics_from_traj.py     #   由轨迹 CSV 计算单次指标
├── 真机工具/                     # 真机脚本，在小车的 Docker 容器内运行
│   ├── teleop_safe.py           #   按住才走的键盘遥控，用 /scan_raw 做 0.35 m 防撞
│   ├── teleop_watchdog.py       #   遥控失联时自动刹车
│   ├── start_teleop.sh          #   在车载屏幕上弹出遥控窗口
│   ├── track_odom.py            #   记录 /odom 轨迹
│   └── nav_run_logger.py        #   发导航目标，自动记录一次实验的指标与轨迹
├── 实验数据/                     # 仿真侧数据
│   ├── 图/                      #   报告插图，图 1–图 14
│   ├── 先导实验数据/             #   首次 A→B 打通的数据、日志与实验报告
│   ├── 重复性实验/               #   三个正式批次的逐次数据，以及汇总表和两张图
│   ├── 路线B_学习型对照结果/      #   PPO 评测结果、五方法对照 75 次逐次数据、策略模型、训练日志
│   └── README_数据索引.md        #   数据说明
└── 真机数据_20261208/            # 真机侧数据
    ├── lab_final.pgm / .yaml    #   实验室地图（12.7 m × 9.8 m，5 cm）
    ├── odom_track_1208.csv      #   遥控建图时的里程计轨迹
    ├── plot_map_traj.py         #   地图 + 轨迹出图
    └── nav_20261208/            #   自主导航逐次指标、12 条轨迹、轨迹叠图与出图脚本
```

### 3.1 代码的来源与入库时的改动

`路线B_学习型对照/`、`重复性实验/`、`repeat_exp/` 三个目录来自做实验的那台 Ubuntu 22.04 机器，当时分别位于 `stand_up_v2/路线B_学习型对照/`、`stand_up_v2/中期答辩/重复性实验/` 和 `~/repeat_exp/`。

- **模型、训练日志和评测结果不在代码目录里**，统一放在 `实验数据/路线B_学习型对照结果/`。原机器上代码目录里的 `models/`、`logs/`、`results*/` 是指向数据目录的符号链接；要在新环境里按默认路径运行，可以照此建链接，或者用 `--model`、`--root` 等参数直接指向数据目录。
- **入库时只改了 6 个脚本里的 10 行写死的个人路径**，换成按脚本位置推算的相对路径或环境变量（`ROS_WS`，默认 `~/rm_nav_ws`）。其余代码与做实验时一致。
- 这些脚本只在原实验机上运行过，没有在全新机器上重跑验证过。

## 4. 环境与依赖

**仿真**

- Ubuntu 22.04，ROS 2 Humble
- Ignition Gazebo Fortress（ign-gazebo 6.18）与 `ros_gz`（随 `ros-humble-ros-gz` 安装）
- Nav2（AMCL、NavFn、DWB、behavior server、bt_navigator）、slam_toolbox
- `colcon`、`rosdep`、`vcstool`
- Python 3：`numpy`、`matplotlib`、`pyyaml`、`pillow`（`rm_nav_ws/src/rmua19_nav/tools/` 下的出图脚本使用）

**学习型方法（Python，不依赖 ROS）**

- `路线B_学习型对照/requirements.txt` 锁定了版本：`numpy 1.26.4`、`gymnasium 0.29.1`、`stable-baselines3 2.3.2`、`matplotlib 3.8.4`、`tensorboard 2.17.0`
- PyTorch（CPU 版即可），由 `路线B_学习型对照/install.sh` 在创建虚拟环境时安装

**真机**

- 幻尔 JetAuto：麦克纳姆轮底盘、RPLIDAR A1、NVIDIA Jetson Nano（4 GB）
- 主机 Ubuntu 18.04；ROS 2 Humble 运行在厂商提供的 Docker 容器 `jetauto` 中
- 厂商 SDK **不随本仓库提供**，需要按厂商文档装好；本仓库只包含自写脚本和对厂商文件的修改说明（见第 7 节）

## 5. 仿真：安装与运行

> 下面的步骤按原实验环境（一台 Ubuntu 22.04 机器）整理，没有在全新机器上从头重跑验证过；如果某一步与你的环境不符，以 [rmua19_nav/README.md](rm_nav_ws/src/rmua19_nav/README.md) 的踩坑记录为线索排查。

**安装**

```bash
# 1) 新建工作空间，放入本仓库的导航包
mkdir -p ~/rm_nav_ws/src && cd ~/rm_nav_ws
git clone <本仓库地址> repo
cp -r repo/rm_nav_ws/src/rmua19_nav src/

# 2) 拉取 RoboMaster-OSS 的仿真依赖（版本已固定），并打上 3 处修改
sudo apt install python3-vcstool
vcs import src < repo/sim.repos
git -C src/rmoss_gazebo apply "$PWD/repo/patches/rmoss_gazebo.patch"
git -C src/rmua19_gazebo_simulator apply "$PWD/repo/patches/rmua19_gazebo_simulator.patch"

# 3) 安装依赖并编译
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

两个补丁为什么是必需的：底盘节点的 `use_odometry` 默认是 `false`，不改参数就不会发布 `/odom`；上游的里程计发布节点又没有注册传感器数据回调，即使发布出来，位姿也全是零。没有这两处修改，AMCL 拿不到可用的里程计，无法定位。

**运行（三个终端）**

```bash
# 每个终端先执行
source /opt/ros/humble/setup.bash && source ~/rm_nav_ws/install/setup.bash

# 终端 1：仿真。默认不显示 3D 画面（最稳）；要看画面另开一个终端执行 ign gazebo -g
ros2 launch rmua19_nav sim.launch.py

# 终端 2：定位 + 导航 + RViz
ros2 launch rmua19_nav navigation.launch.py

# 终端 3：发目标点 B(3.5, 2.0)。机器人出生在 A(-3.5, -2.0)
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.5, y: 2.0}, orientation: {w: 1.0}}}}"
```

机器人会绕开场内的 7 个木箱，自主行驶约 8.3 m 到达 B 点，目标动作返回 `SUCCEEDED`。

**记录轨迹并出图**

```bash
python3 ~/rm_nav_ws/src/rmua19_nav/tools/record_trajectory.py --out /tmp/traj.csv --duration 200 &
python3 ~/rm_nav_ws/src/rmua19_nav/tools/plot_trajectory.py --csv /tmp/traj.csv \
    --out /tmp/traj.png --start -3.5 -2.0 --goal 3.5 2.0
```

## 6. 学习型方法：训练、评测与同场对照

这一部分是 Python 代码，和 Nav2 工作空间分开，使用自己的虚拟环境。各脚本更细的说明见 [路线B_学习型对照/README.md](路线B_学习型对照/README.md) 和 [路线B_学习型对照/gazebo/README.md](路线B_学习型对照/gazebo/README.md)。下面的命令按原实验的流程整理，没有在全新机器上重跑过。

**安装**

```bash
cd 路线B_学习型对照
bash install.sh                 # 创建 .venv 并安装依赖
source .venv/bin/activate
```

**训练与评测（2D 环境，不需要 ROS）**

```bash
D=../实验数据/路线B_学习型对照结果     # 已有的模型、训练日志和评测结果都在这里

python verify_env.py               # 随机障碍环境自检
python verify_field_env.py         # RMUA19 场地环境自检

python train_ppo.py --env random --timesteps 500000 --n-envs 8     # 先小规模跑通
python train_ppo.py --env field  --timesteps 2000000 --n-envs 8    # 正式训练（带早停）

python evaluate.py --env field --model $D/models/field/ppo_field_final.zip \
    --vec-normalize $D/models/field/vec_normalize_field_final.pkl --outdir results_field
python make_plots.py --traj results_field/eval_trajectories.npz --outdir results_field/figures
```

`--env` 有三种：`random`（10 m × 10 m，随机圆障碍）、`field`（RMUA19 场地的几何复现）、`field_real`（场地环境，按真实激光口径）。训练产物默认写到当前目录的 `models/` 和 `logs/`，评测结果写到 `--outdir`。

**部署到 Gazebo，与经典规划器同场对照**

```bash
# 先加载 ROS 2 和第 5 节编好的工作空间，再进入代码目录
source /opt/ros/humble/setup.bash && source ~/rm_nav_ws/install/setup.bash
cd 路线B_学习型对照 && source .venv/bin/activate
D=../实验数据/路线B_学习型对照结果

# 1) 导出策略：把训练好的模型转成 .npz，推理节点只依赖 numpy（gazebo/ 下已附三个导出好的策略）
python gazebo/export_policy.py --model $D/models/field_real/ppo_field_real_final.zip \
    --vec-normalize $D/models/field_real/vec_normalize_field_real_final.pkl \
    --env field_real --out gazebo/policy_field_real.npz --selftest

# 2) 单次运行 A→B：PPO 和 Nav2/DWB 各一次
bash gazebo/run_ppo_gazebo.sh -3.5 -2.0 3.5 2.0 gazebo/policy_field.npz /tmp/ppo A2B
bash gazebo/run_dwb_gazebo.sh -3.5 -2.0 3.5 2.0 /tmp/dwb A2B

# 3) 批跑：5 个场景，每个场景重复 3 次，每种方法 15 次
OUT=/tmp/results_gazebo
bash gazebo/run_all_scenarios.sh 3 gazebo/policy_field.npz $OUT dwb,ppo,mppi      # DWB（差速）、PPO、MPPI
DWB_DIR_NAME=dwb_holo NAV2_PARAMS=$PWD/gazebo/nav2_params_holo.yaml \
    bash gazebo/run_all_scenarios.sh 3 dummy $OUT dwb                             # DWB-全向
DWB_DIR_NAME=dwb_holo_matched NAV2_PARAMS=$PWD/gazebo/nav2_params_holo_matched.yaml \
    bash gazebo/run_all_scenarios.sh 3 dummy $OUT dwb                             # DWB-全向 + 合速度匹配

# 4) 汇总：每次运行写进 per_run.csv，分方法、分场景的汇总写进 summary.json，并出两张图
python gazebo/analyze_gazebo.py --root $OUT --methods dwb,ppo,dwb_holo,dwb_holo_matched,mppi
```

- 三种对照配置由 `gazebo/make_holonomic_params.py` 和 `gazebo/make_mppi_params.py` 从 `rmua19_nav` 的默认参数生成，仓库里已附生成结果。
- `gazebo/lateral_stats.py` 统计横向运动占比；`gazebo/diagnose_2d_scenarios.py` 在 2D 环境里重放同一场景，用来判断 PPO 的失败是策略问题还是 Gazebo 特有的。
- 75 次运行以小时计，建议用 `nohup` 或 `tmux` 放在后台跑。脚本默认从 `~/rm_nav_ws` 加载工作空间，位置不同时用环境变量 `ROS_WS` 指定。

**重复性实验的批跑**

```bash
# 第一批与追加批次：固定 A→B 重复跑 N 次（默认 15），每次约 1 分钟。
# 第二个参数是输出目录，务必给一个新的：默认写进 实验数据/重复性实验/，会覆盖已有批次
cd 重复性实验
nohup bash run_repeat_ab.sh 15 /tmp/repeat_new > /tmp/repeat_batch.log 2>&1 &
../路线B_学习型对照/.venv/bin/python summarize_repeat.py --root /tmp/repeat_new    # 汇总并出图

# 第二批（独立实现）：每轮重启仿真再跑，产物写到当前目录的 repeat_results/
cd ../repeat_exp && FASTDDS_BUILTIN_TRANSPORTS=UDPv4 bash run_repeat.sh 15
```

## 7. 真机：部署与运行

**对厂商文件的两处修改**（厂商 SDK 不在本仓库中，这里只说明改了什么）

1. `peripherals/launch/include/sllidar_a1.launch.py`：雷达驱动的 `serial_port` 被设成了底盘扩展板的串口 `/dev/ttyACM0`，改回雷达串口 `/dev/lidar`。
2. `/etc/udev/rules.d/lidar.rules`：改为按 USB 串口芯片型号（`1a86:7523`）生成 `/dev/lidar`，并加上 `ENV{ID_MM_PORT_IGNORE}="1"`，避免调制解调器管理服务占用串口。

**每次上电后的固定步骤**

```bash
# 电脑与小车在同一局域网下
ssh jetauto@<小车 IP>
sudo systemctl stop start_app_node.service     # 厂商 ROS 1 自启服务会占用雷达和底盘的串口，必须先停
docker exec -it -u ubuntu jetauto bash         # 进入 ROS 2 Humble 容器

# 容器内
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/.robotrc
mkdir -p /home/ubuntu/maps                     # 把本仓库 真机工具/ 下的脚本拷到这个目录
```

**建图**

```bash
# 终端 A：底盘 + 雷达 + slam_toolbox（自带底盘，不要再另起雷达节点）
ros2 launch slam slam.launch.py

# 终端 B：安全遥控。按住 w/s/a/d 才走，q/e 左右平移，松手即停
python3 /home/ubuntu/maps/teleop_safe.py

# 终端 C：遥控失联自动刹车；同时记录里程计轨迹
python3 /home/ubuntu/maps/teleop_watchdog.py &
python3 /home/ubuntu/maps/track_odom.py /home/ubuntu/maps/odom_track.csv

# 走完后存图（这台机器上要放宽超时）
ros2 run nav2_map_server map_saver_cli -f /home/ubuntu/maps/lab --ros-args -p save_map_timeout:=10.0
```

麦克纳姆轮底盘用手推不动，所以建图靠遥控。厂商自带的键盘遥控是“按一下就一直走”的，没有防撞，不建议使用。

**导航**

```bash
# 把地图的 .pgm 和 .yaml 拷到 /home/ubuntu/ros2_ws/src/slam/maps/，然后启动
ros2 launch navigation navigation.launch.py map:=<地图文件名，不带后缀>

# 发一个目标点，自动记录这一次的指标和轨迹
python3 /home/ubuntu/maps/nav_run_logger.py --layout open_A2B --run 1 \
    --goal 4.75 -1.75 --goal-yaw 1.222 --timeout 90 --csv /home/ubuntu/maps/nav_runs.csv
```

- AMCL 的默认初始位姿是地图原点，也就是建图时的起点。导航前把车放回建图起点，或者向 `/initialpose` 发布实际位姿。
- 上面的目标坐标对应本仓库所附的实验室地图，换地图后需要重新选点。
- `nav_run_logger.py` 每次运行向 CSV 追加一行，并把这次 AMCL 轨迹存成单独的文件。成功判定是动作返回 `SUCCEEDED` 且终点误差小于 0.30 m。

## 8. 数据与出图

| 位置 | 内容 |
|---|---|
| `实验数据/先导实验数据/` | 首次 A→B 打通：轨迹 CSV、指标 JSON、到目标距离时序、运行日志、先导实验报告（Markdown） |
| `实验数据/重复性实验/原始数据/` | 官方批次 15 次的逐次结果 |
| `实验数据/重复性实验/复现批次_20261017/` | 独立实现复现的 15 次 |
| `实验数据/重复性实验/批次_20261017_n10/` | 追加的 10 次 |
| `实验数据/重复性实验/` 下的 CSV 与 PNG | 三个批次的汇总表、指标分布图、轨迹叠图 |
| `实验数据/路线B_学习型对照结果/results/` | 2D 环境 100 个种子的评测结果 |
| `实验数据/路线B_学习型对照结果/results_gazebo/` | 五方法对照 75 次逐次数据 `per_run.csv`、汇总 `summary.json`、对照说明与图 |
| `实验数据/路线B_学习型对照结果/models/`、`logs/` | PPO 策略模型（Stable-Baselines3 格式）与训练日志 |
| `实验数据/图/` | 报告插图，图 1–图 14 |
| `真机数据_20261208/` | 实验室地图、里程计轨迹、建图截图、地图与轨迹的出图 |
| `真机数据_20261208/nav_20261208/` | 自主导航逐次指标 CSV、12 条 AMCL 轨迹、轨迹叠图与出图脚本 |

真机侧的两张图可以用仓库里的脚本重新生成（需要 `pillow`）：

```bash
python 真机数据_20261208/plot_map_traj.py 真机数据_20261208
python 真机数据_20261208/nav_20261208/plot_nav_traj.py
```

`nav_run_logger.py` 输出的 CSV 每行字段如下：
`layout, run, time, goal_x, goal_y, result, final_x, final_y, yaw_deg, distance_error_m, time_s, path_m, min_scan_m, success`。

## 9. 已知局限

1. **PPO 的部署问题没有修复。** PPO 在 Gazebo 中成功率 73.3%，失败的根因已经定位（训练环境里碰到障碍即终止回合，策略没有学过贴障后如何脱困），但修复方案没有实施。
2. **样本量有限。** 五方法对照每种配置只有 15 次，真机导航只有 5 次，只支持趋势性结论。
3. **PPO 部署时的观测口径有让步。** 部署时用“静态地图 + 里程计”重建观测，而不是实时激光。
4. **动态障碍没有在 Gazebo 中验证。** 同场对照里的障碍全是静态木箱，动态障碍只在 2D 训练环境里覆盖。
5. **真机实验只覆盖开阔的静态区域。** 没有在真机上测试密集绕障和动态障碍。
6. **真机与仿真的配置不同。** 真机使用厂商的 Nav2 参数，速度上限只有仿真的四分之一；车尾方向没有激光观测；轮式里程计有漂移。

## 10. 第三方组件

| 组件 | 说明 |
|---|---|
| [rmoss_core](https://github.com/robomaster-oss/rmoss_core)、[rmoss_interfaces](https://github.com/robomaster-oss/rmoss_interfaces)、[rmoss_gazebo](https://github.com/robomaster-oss/rmoss_gazebo)、[rmoss_gz_resources](https://github.com/robomaster-oss/rmoss_gz_resources)、[rmua19_gazebo_simulator](https://github.com/robomaster-oss/rmua19_gazebo_simulator) | RoboMaster-OSS 的仿真支持包，Apache-2.0。本仓库不包含其源码，通过 `sim.repos` 引用固定版本，修改以 `patches/` 给出 |
| [Nav2](https://github.com/ros-planning/navigation2)、[SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)、ros_gz / Ignition Gazebo | Apache-2.0 |
| [Stable-Baselines3](https://github.com/DLR-RM/stable-baselines3)、[Gymnasium](https://github.com/Farama-Foundation/Gymnasium)、PyTorch | PPO 训练框架、环境接口与深度学习框架，MIT / BSD-3 |
| 幻尔 JetAuto 厂商 SDK | 商业授权，不随本仓库分发 |
