# Gazebo 同场部署（层次二）：把 PPO 策略搬进 RMUA19 仿真

> 本目录实现 `compare_with_dwb.md` 里的**层次二（同场部署）**：把训练好的 PPO 策略
> 封装成 ROS 2 节点，与 Nav2 的**两个经典局部规划器（DWB / MPPI）**在**同一张地图、同一组障碍、
> 同一组起终点**下运行，用统一口径计算五项指标做对照。

> **入库说明**：下文的 `../results_gazebo/`（以及 `results*/`、`models/`）在仓库里对应
> `实验数据/路线B_学习型对照结果/` 下的同名目录，详见上级目录 README 开头的说明。

## 1. 组成

| 文件 | 作用 |
|---|---|
| `sim_field.launch.py` | 启动 RMUA19 仿真（可指定出生位姿；修复了 [/clock 桥接、LightBarController 段错误、world 竞态] 等坑） |
| `ppo_nav_node.py` | **PPO 推理节点**（只依赖 rclpy + numpy；策略已导出为 npz） |
| `dwb_driver.py` | **经典基线驱动**（Nav2 `NavigateToPose` 动作客户端，同时记录轨迹） |
| `run_ppo_gazebo.sh` | 跑一次 PPO：起仿真 → 跑节点 → 写轨迹/状态 → 清理 |
| `run_dwb_gazebo.sh` | 跑一次 DWB：起仿真 + Nav2 → 发目标 → 写轨迹/状态 → 清理 |
| `run_all_scenarios.sh` | 批量跑「场景 × 方法 × 重复次数」 |
| `metrics.py` | 统一指标计算（成功 / 碰撞 / 时间 / 路径 / 平均最小障碍距离） |
| `analyze_gazebo.py` | 汇总 + 出对照表与图 |
| `lateral_stats.py` | 从轨迹反算**车体系侧向速度**（证明"横移是否真的生效"，5 个方法同口径） |
| `export_policy.py` | 把 `.zip` 策略导出成 `.npz`（无 torch 依赖的纯 numpy 推理） |
| `capture_screenshots.sh` | 开 GUI 连接仿真、跑一次 PPO 并抓 4 帧截图（报告用） |
| `make_holonomic_params.py` | 生成"全向（holonomic）"Nav2 参数变体（修正 DWB 差速配置 + AMCL 运动模型，做公平对照） |
| `make_mppi_params.py` | 生成 **MPPI（全向）** Nav2 参数变体（`nav2_mppi_controller::MPPIController` + `motion_model: Omni`），补齐"与 MPPI 对照"（第二个经典局部规划器） |
| `diagnose_2d_scenarios.py` | 把 Gazebo 的 5 个场景拿回 2D 环境复跑，判断失败是"策略问题"还是"Gazebo 特有" |

## 2. 观测/动作如何与训练对齐

| 项 | 训练环境（`env/rmua19_field.py`） | 部署节点 |
|---|---|---|
| 激光 | 64 束，量程截断 5 m，归一化 | 400 束降采样到 64 束，`range_min/max` 清洗后截断 5 m，归一化 |
| 目标 | 机体系 `(gx, gy)/5` | odom 位姿求 `(dx,dy)` 再旋到机体系 `/5` |
| 速度 | 上一步**指令** `/(vmax,vmax,wmax)` | 上一条**已发布指令**（与训练一致） |
| 动作 | `[-1,1]³ × (0.8, 0.8, 1.8)` | 相同 |
| 控制频率 | 10 Hz | 10 Hz（超时按**仿真时间**判定，与 RTF 无关） |

## 3. 四个必须知道的工程事实（实测）

1. **里程计坐标系以世界系为原点**：`rmoss_gz_base` 的 `/robot_base/odom` 首帧就是出生点
   坐标（不是从 0 开始），所以 odom ≈ map，发目标时直接用 map 坐标即可。
2. **Ignition 的 server 进程名是 `ign gazebo`（不是 `gzserver`）**：清理不干净会残留多个
   仿真同时跑，`/clock` 与机器人互相污染。本目录脚本用 `pkill -9 -f 'ign gazebo'` 清理。
3. **Nav2 起动偶发卡死 → 就绪判据看日志字符串、且自动重试一次**（2026-10-14 实测）：
   `lifecycle_manager` 偶发卡在 `Configuring behavior_server`（`change_state` 服务响应超时），
   此时 `ros2 lifecycle get` 也会一起卡住。`run_dwb_gazebo.sh` 因此改用**日志字符串**
   `Managed nodes are active` 作就绪判据（每 10 s 查一次、单次 `timeout 5` 兜底），
   **未就绪就清理并自动重试一次**（`start_stack()` 封装），把等待从"可能无限"压到 ~90 s。
4. **`dwb_driver.py` 等动作服务器必须有界**（同上）：`ActionClient.wait_for_server()` 默认
   **无限等待**，而它跑在 `main()` 的 spin 循环**之外**，所以 `tick()` 里的墙钟兜底**没有机会执行**
   → DDS 发现偶发失败时 driver 会一直挂到外层脚本把它 kill（该次运行的 status/traj **静默缺失**）。
   现已改为 `server_wait`（默认 45 s）有界等待，超时即写 `{"result": "no_action_server"}` 退出。

## 4. 关键科研发现：sim-to-sim 差异不是"噪声"，而是"建模约定"

第一次直接把在"随机圆环境"训练的 PPO 搬到 Gazebo → **完全失败**（40 s 只挪了 1.1 m，
最后撞上木箱）。逐层排查后定位到**最关键的差异**：

> 训练环境的激光量的是"**膨胀机器人半径后的障碍**"（即到车体外廓的间隙），
> 而 Gazebo 的 `gpu_lidar` 量的是**障碍真实表面**。两者相差恰好一个 `robot_radius = 0.30 m`。

用 2D 环境复现（把激光换成"真实表面测距"）后，同一个策略**在第 11 步就撞车**，
与 Gazebo 里的失败模式一致；把激光换回"膨胀"约定则 174 步成功。
→ 于是新增环境 `field_real`（真实激光模型 + 车身自遮挡扇区），重新训练后再部署。

（另一个实测事实：Gazebo 激光在**车身自遮挡扇区**（约 163°–197°）有固定短返回 ~0.17–0.25 m，
并在 ~157°–205° 有 `-inf` 无效返回；`field_real` 把该扇区显式建模为固定短返回。）

用真实表面口径重训的策略（`field_real`）在 2D 里成功率也只有 13–16 %，
搬到 Gazebo 仍然超时/打转。最终采用的部署方式是 **`obs_source:=map`**：
由**已知静态地图 + 里程计位姿**做 64 束射线-AABB（矩形按机器人半径膨胀），
重建与训练**完全同口径**的观测。

> ⚠️ 诚实标注：这意味着本对照实际是"**静态地图 + 学习型局部策略**" vs "经典局部规划器"，
> **不是**纯激光端到端策略。DWB 同样使用静态地图/代价地图，故两者对地图的依赖是对称的。
> 详见 `../results_gazebo/RESULTS_GAZEBO.md`。

节点参数：`-p obs_source:=map|scan`（默认 `map`）。`scan` 表示用真实激光（端到端口径）。

## 5. 怎么跑

```bash
source /opt/ros/humble/setup.bash
source ~/rm_nav_ws/install/setup.bash
cd <项目根>

# 1) 导出策略（无 torch 推理）
.venv/bin/python gazebo/export_policy.py \
  --model models/field_real/ppo_field_real_final.zip \
  --vec-normalize models/field_real/vec_normalize_field_real_final.pkl \
  --env field_real --out gazebo/policy_field_real.npz --selftest

# 2) 跑一次（A→B）
bash gazebo/run_ppo_gazebo.sh -3.5 -2.0 3.5 2.0 gazebo/policy_field.npz /tmp/ppo A2B
bash gazebo/run_dwb_gazebo.sh -3.5 -2.0 3.5 2.0 /tmp/dwb A2B

# 3) 批量跑（场景 × 方法 × 重复）+ 汇总
bash gazebo/run_all_scenarios.sh 3 gazebo/policy_field.npz results_gazebo
.venv/bin/python gazebo/analyze_gazebo.py --root results_gazebo

# 4) 公平性对照：DWB 开全向（原配置把麦轮当差速车跑）
python3 gazebo/make_holonomic_params.py        # 生成 nav2_params_holo*.yaml
DWB_DIR_NAME=dwb_holo NAV2_PARAMS=$PWD/gazebo/nav2_params_holo.yaml \
  bash gazebo/run_all_scenarios.sh 3 dummy results_gazebo dwb
#    再对齐合速度包络（max_speed_xy: 0.8 → 1.131），约 55 分钟
DWB_DIR_NAME=dwb_holo_matched NAV2_PARAMS=$PWD/gazebo/nav2_params_holo_matched.yaml \
  bash gazebo/run_all_scenarios.sh 3 dummy results_gazebo dwb
.venv/bin/python gazebo/analyze_gazebo.py --root results_gazebo \
  --methods dwb,ppo,dwb_holo,dwb_holo_matched

# 5) ★ 与 MPPI 对照（经典局部规划器：DWB vs MPPI）
python3 gazebo/make_mppi_params.py              # 生成 nav2_params_mppi.yaml（MPPIController + Omni）
bash gazebo/run_all_scenarios.sh 3 dummy results_gazebo mppi   # 15 次（实测约 30 min）
.venv/bin/python gazebo/analyze_gazebo.py --root results_gazebo \
  --methods dwb,ppo,dwb_holo,dwb_holo_matched,mppi

# 6) 2D 对照诊断（判断失败归因：策略问题 or Gazebo 特有）
.venv/bin/python gazebo/diagnose_2d_scenarios.py \
  --model models/field/ppo_field_final.zip \
  --vec models/field/vec_normalize_field_final.pkl --repeats 5 --yaw-sweep top
```

> ⚠️ **注意（易踩坑）**：跑全向变体时**必须同时把 AMCL 换成 `OmniMotionModel`**
> （`make_holonomic_params.py` 已包含这一项）。只开控制器横移而不改 AMCL，
> 定位预测与真实运动不一致 → 全局规划器频繁 `failed to create plan` 而 abort
> （实测 12 次里有 4 次，且集中在 `top` 场景）。证据保留在
> `results_gazebo/dwb_holo_diffamcl/`，可作"半套配置"的反例。
>
> ⚠️ 另外：部署所用的策略是 **`policy_field.npz`，它来自 `models/field/ppo_field_final.zip`**
> （**不是** `best_model.zip`）。用错模型会得出完全错误的诊断结论
> —— 核对方法：比较导出权重与 zip 的 `mlp_extractor.policy_net[0].weight`，`max|diff| = 0`。

## 6. 结果（N = 15 / 方法；5 个方法配置 = 75 次运行，5 场景 × 3 次）

| 指标 | Nav2/DWB（差速，原配置） | PPO（学习型） | Nav2/DWB（全向） | Nav2/DWB（全向+合速度匹配） | **Nav2/MPPI（全向）** |
|---|---|---|---|---|---|
| 成功率 | **93.3 %** | 73.3 % | **93.3 %** | **100.0 %** | **100.0 %** |
| 碰撞率 | **6.7 %** | 26.7 % | **6.7 %** | **0.0 %** | **0.0 %** |
| 超时率 | 0.0 % | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| 平均导航时间 (s) | 18.91 | 18.65 | 19.76 | **18.13** | 19.04 |
| 平均路径长度 (m) | 8.45 | 9.32 | **8.29** | 8.35 | 8.53 |
| 平均最小障碍距离 (m) | 0.218 | 0.274 | 0.239 | 0.239 | **0.326** |

> **把 DWB 的横移能力还回去（全向变体）后，成功率与碰撞率完全不变**（93.3 % / 6.7 %）——
> 说明"经典栈更可靠"的结论**不是**由"DWB 被当成差速车跑"造成的，结论是稳健的。
> 全向变体路径略短（8.29 m）但耗时略长（19.76 s）；横移确实生效（71.9 % 的移动步有侧向速度，
> 而差速配置是 0.0 %；口径见 `lateral_stats.py`）。
>
> **再把合速度上限也对齐训练环境**（`max_speed_xy: 0.8 → 0.8√2 = 1.131`）后，该变体 15/15 成功、
> 0 碰撞、平均 18.13 s（五个配置里最快），平均离障与全向变体相同（0.239 m）。
> ⚠️ 但**不要过度解读**：差速/全向各自的那 1 次碰撞落在不同的运行上（`B2A_r1` / `bottom_r2`），
> 每场景只有 N = 3，故 93.3 % → 100.0 % 只是 **1/15 的边界样本**，不足以声称"包络匹配带来系统性改善"。
>
> **★ 2026-10-14 追加 MPPI 对照（第二个经典局部规划器）**：用 `make_mppi_params.py` 把 `FollowPath`
> 换成 `nav2_mppi_controller::MPPIController`（`motion_model: Omni`、`batch_size: 2000`）后重跑 15 次，
> 结果 **15/15 成功、0 碰撞、0 超时**，平均 19.04 s / 8.53 m，**平均最小离障 0.326 m 为全场最高**
> （逐次最低也有 0.121 m，从未接近碰撞）。
> → **改成 MPPI 后"经典栈更可靠"的结论同样成立**（PPO 仍只有 73.3 %）；
> MPPI 与 DWB 之间的差异是"更保守、略慢"的量级差异，不是可靠性差异。
> ⚠️ MPPI **没有** `max_speed_xy`（只有逐轴 ±0.8 → 合速度 ≤ 1.131 m/s），
> 所以它天然与**全向+合速度匹配**那一列同口径，**不要**拿它和差速 `dwb` 列做"谁更保守"的对比。
> 详见 `../results_gazebo/RESULTS_GAZEBO.md` 第 2.2 节与第 4 节第 8/9 条。
>
> ⚠️ MPPI 参数与官方默认的两处偏离（必须写进报告）：① `CostCritic.consider_footprint: false`
> （本工程 costmap 是**圆形** `robot_radius: 0.30`，官方默认 `true` 会让 `controller_server` 在
> configure 阶段直接 FATAL 退出，实测 2026-10-14）；② `batch_size: 2000`（默认 1000，本机 20 核可承受）。

- 完整数据与讨论：`../results_gazebo/RESULTS_GAZEBO.md`
- 五项指标对照表：`../results_gazebo/COMPARISON.md`
- 同场景**五方法**轨迹叠图：`../results_gazebo/figures/overlay_scenarios.png`
  （DWB 差速 橙 / PPO 蓝 / DWB 全向 绿 / DWB 全向+合速度匹配 红 / **MPPI 全向 紫**；同场同起终点叠画）
- 指标柱状对比：`../results_gazebo/figures/metrics_compare.png`
- Gazebo 实景与策略运行截图：`../results_gazebo/figures/gazebo_gui.png`、`gazebo_ppo_snapshots.png`
- **PPO 失败归因的 2D 诊断图**：`../results_gazebo/figures/diagnose_2d.png`

一句话：**经典栈更可靠（4 个经典配置 93.3 % / 93.3 % / 100 % / 100 %（MPPI） vs PPO 73 %），
学习型策略更保守（平均离障 0.274 m > DWB 的 0.218–0.239 m）但路径更长，而 MPPI 是全场最保守
（0.326 m）也最慢（19.04 s）；**
PPO 的失败全部在 `top` 场景（3/3），但 2D 同策略对照 5/5 成功 → 那是"Gazebo 里碰撞不终止、策略缺脱困行为"
的**部署侧问题**，不是策略泛化能力不足。**
