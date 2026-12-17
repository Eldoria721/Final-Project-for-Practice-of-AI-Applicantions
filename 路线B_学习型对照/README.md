# 路线 B（学习型对照）：RoboMaster 全向底盘导航的深度强化学习对照实验

> 本目录是开题研究「可行性先导实验」**之后**的内容：在可行性实验已证明
> `RMUA19 仿真 + 2D 激光 + AMCL + Nav2`（NavFn 全局规划 + DWB 局部控制）能在
> Gazebo 中完成 A→B 自主导航之后，用**深度强化学习（DRL）**训练一个端到端局部
> 避障策略，并在统一的五项指标下与经典规划器（DWB/MPPI）做对照。

> **入库说明（2026-12-17）**：本目录在原实验机上位于 `stand_up_v2/路线B_学习型对照/`，现已并入课程仓库。
> - 下文提到的 `models/`、`logs/`、`results*/` 在原机器上是指向数据目录的符号链接；仓库里对应的实体在
>   **`../实验数据/路线B_学习型对照结果/`** 下的同名目录里，没有随代码再放一份。要让脚本按默认路径找到它们，
>   可以在本目录下建同名符号链接，或者用 `--model`、`--root` 等参数直接指向数据目录。
> - 入库时只改了 4 处写死的个人路径：`gazebo/` 下 3 个脚本里 `source` 工作空间的路径改为环境变量 `ROS_WS`
>   （默认 `~/rm_nav_ws`），截图脚本的辅助脚本 `shot.py` 挪到了 `gazebo/` 下。其余代码与做实验时一致。

## 0. 定位与诚实声明

- **这是方法对比研究，不是算法创新。** 使用的算法是现成的 PPO（stable-baselines3），
  没有发明新算法，也没有新的网络结构或训练技巧。
- 训练环境是**理想化的 2D 纯几何环境**（理想圆障碍、无传感器噪声、理想全向运动学、
  无执行时延），与 Gazebo 之间存在 **sim-to-sim 差异**。
- 因此在**未做同场部署**之前，本目录的数据只能支撑"趋势性结论"
  （例如"学习型方法在动态障碍下的行为差异"），**不能**下"谁更强"的严格结论。
  详细的对照设计与边界说明见 [`compare_with_dwb.md`](compare_with_dwb.md)。

## 1. 目录结构

```
路线B_学习型对照/
├── env/
│   ├── omnidirectional_nav.py    # 通用轻量环境（10×10，随机圆障碍）
│   └── rmua19_field.py           # 与 Gazebo RMUA19 场地一致的环境（围墙+7木箱；可切换真实激光口径）
├── verify_env.py                 # 通用环境自检（17 项）
├── verify_field_env.py           # 场地环境自检（射线-AABB vs 暴力采样等，10 项）
├── train_ppo.py                  # 训练（--env random|field|field_real）
├── evaluate.py                   # 评估（100 固定种子，五项指标，CSV）
├── make_plots.py                 # 代表性轨迹图（成功/碰撞/超时）
├── make_report_figures.py        # 报告用汇总图（训练曲线/评测汇总/环境截图）
├── gazebo/                       # ★层次二：同场部署（PPO vs Nav2/DWB）——见 gazebo/README.md
├── install.sh                    # 一键装环境
├── requirements.txt              # 依赖清单（锁定版本）
├── README.md                     # 本文件
└── compare_with_dwb.md           # 与 Nav2 DWB/MPPI 的对照设计（三个层次）
```

运行时产物：

```
.venv/                    虚拟环境
models/                   random 环境模型；models/field、models/field_real 为场地环境模型
logs/                     TensorBoard 日志（含 logs/field、logs/field_real）
results/                  【最终模型】五项指标 + 轨迹 + figures/ + RESULTS.md
results_best/             【EvalCallback 最优模型】同名文件
results_field/            场地环境（间隙口径）2D 评测
results_field_real/       场地环境（真实激光口径）2D 评测
results_gazebo/           ★同场部署结果（COMPARISON.md / RESULTS_GAZEBO.md / figures/）
```

## 2. 安装

```bash
bash install.sh          # 创建 .venv 并装依赖（含 CPU 版 PyTorch）
source .venv/bin/activate
```

> 说明：本机 Ubuntu 22.04 精简安装缺少 `python3-venv/ensurepip` 且无免密 sudo，
> `install.sh` 会自动回退到 pip 安装的 `virtualenv`（无需 root）。
> 未检测到可用 NVIDIA 显卡，`install.sh` 安装 **CPU 版 PyTorch**（2D 环境 CPU 训练足够快）。

## 3. 环境规格（`env/omnidirectional_nav.py`）

| 项目 | 规格 |
|---|---|
| 场地 | 10 × 10 m 正方形，`x, y ∈ [-5, 5]` |
| 机器人 | 麦轮全向底盘，等效半径 `0.22 m`，可前进 / 横移 / 自转 |
| 控制周期 | `dt = 0.1 s`，单回合上限 `max_steps = 400` |
| 状态 | 位置 `(x, y)`、朝向 `theta`、速度 `(vx, vy, omega)` |
| 运动学 | `wx = vx·cosθ − vy·sinθ`，`wy = vx·sinθ + vy·cosθ`，`x += wx·dt`，`y += wy·dt`，`θ = (θ + ω·dt) mod 2π` |
| 激光 | 64 束，360° 均匀，最大量程 5 m；射线-圆求交，归一化到 `[0, 1]` |
| 障碍 | 8 静态圆 + 3 动态圆（半径 0.2–0.5 m；动态 0.4 m/s，边界反弹） |
| 观测 | 69 维 float32 = 64 激光 + 2 机体系目标点（÷5）+ 3 归一化速度 |
| 动作 | 3 维连续 `[-1, 1]` → `(vx, vy, w) = 动作 × (1.0, 1.0, 2.0)` |

奖励（逐项累加）：

| 事件 | 奖励 | 终止 |
|---|---|---|
| 到达目标（距离 < 0.3 m） | +200 | 是 |
| 碰撞（到障碍表面距离 < 0） | −100 | 是 |
| 每步进步 `(上一步到目标距离 − 当前距离) × 10` | 动态 | 否 |
| 贴障惩罚（最近障碍 < 0.35 m）`−(0.35 − d) × 2` | 负 | 否 |
| 每步时间惩罚 | −0.05 | 否 |

**为确保训练可收敛而做的、规格未明确规定处的合理约定**（已在代码注释标注）：

- 起点 / 目标点在 `[-4, 4]²` 内随机采样，且两者距离 ≥ 3.0 m；
- 场地外沿视为硬墙：机器人位置被裁剪在地图内（不越界）；
- 达到目标与碰撞同时判定时，以"到达目标"优先。

## 4. 使用流程

```bash
source .venv/bin/activate

# (1) 环境自检：17 项检查，全通过说明环境实现正确（验收标准 2）
python verify_env.py

# (2) 训练：先小规模验证全链路（验收标准 3：跑满 50 万步 + TensorBoard 曲线）
python train_ppo.py --timesteps 500000 --n-envs 8

# (3) 训练：出正式结果（200 万步）
python train_ppo.py --timesteps 2000000 --n-envs 8

# (4) 评估：100 个固定随机种子场景，输出五项指标 + CSV + 轨迹
python evaluate.py

# (5) 画代表性轨迹图（成功 / 碰撞 / 超时）
python make_plots.py

# (6) 画报告用汇总图（训练曲线 / 评测汇总 / 环境"截图"）
python make_report_figures.py

# TensorBoard
tensorboard --logdir logs        # 看 rollout/ep_rew_mean、eval/success_rate
```

### 训练脚本关键设置

- 并行环境：`make_vec_env(..., n_envs=8, vec_env_cls=SubprocVecEnv)`（真并行；GPU 可加到 16）。
- 归一化：训练环境 `VecNormalize(norm_obs=True, norm_reward=True, clip_obs=10.0)`；
  评估环境共享统计（`EvalCallback` 自动 `sync_envs_normalization`）。
- PPO：`MlpPolicy, lr=3e-4, n_steps=1024, batch_size=64, n_epochs=10, gamma=0.99, gae_lambda=0.95, ent_coef=0.01`。
- 回调：`EvalCallback`（每 5 万步评估 20 个 episode，确定性）+ `StopTrainingOnNoModelImprovement`（连续 5 次无提升早停）。
- 保存：`models/best_model.zip` + `models/vec_normalize_best.pkl`（最优），
  `models/ppo_omnidirectional_final.zip` + `models/vec_normalize_final.pkl`（最终）。

> ⚠️ **最容易踩的坑**：评估时**必须**加载训练时的 `VecNormalize` 统计
> （`evaluate.py` 默认加载 `vec_normalize_best.pkl`）。否则观测分布偏移会让策略性能严重下降。

## 5. 评估指标（口径与 DWB 严格对齐）

| 指标 | 定义 |
|---|---|
| 成功率 | 到达目标且未碰撞的占比 |
| 平均导航时间 | 平均 `steps × dt`（秒） |
| 平均路径长度 | 平均轨迹累计长度（米） |
| 碰撞率 | 发生碰撞的占比 |
| 平均最小障碍距离 | 全程"每步到最近障碍表面距离"的均值（米） |

结果文件：

- `results/eval_results.csv`：每个 episode 一行（含 seed、success、collision、timed_out、steps、time_s、path_length_m、mean_min_obstacle_dist_m）。
- `results/eval_summary.json`：五项指标汇总（另含仅成功回合的补充口径）。
- `results/eval_trajectories.npz`：轨迹与障碍布局（供画图）。
- `results/figures/`：图片
  - `traj_{success,collision,timeout}_seed*.png`：单场景轨迹图（代表性场景）
  - `trajectory_overview.png`：代表性场景总览网格
  - `training_curves.png`：训练曲线（回合奖励 / 成功率 / 评估指标）
  - `eval_summary.png`：评测汇总（结果构成 + 时间/路径 + 安全裕度）
  - `env_render.png`：环境俯视"截图"（机器人 + 64 束激光射线 + 障碍 + 轨迹）

## 6. 实验结果

正式训练 200 万步（早停于 120 万步）；在 **100 个固定随机种子**场景上评测（确定性策略）：

| 指标 | PPO（本目录，轻量 2D 环境） | DWB（Gazebo 同场，N=15，见第 9 节） |
|---|---|---|
| 成功率 | **93.0 %** | 93.3 % |
| 平均导航时间 (s) | **7.22**（仅成功回合 6.78） | 18.91 |
| 平均路径长度 (m) | **8.19**（仅成功回合 7.80） | 8.45 |
| 碰撞率 | **5.0 %** | 6.7 % |
| 平均最小障碍距离 (m) | **0.900** | 0.218 |

> ⚠️ **这一行不是"同场"比较**：左列是**轻量 2D 理想环境**（无噪声、理想运动学、随机圆障碍），
> 右列是 **Gazebo 真实物理 + Nav2 栈**（AMCL 定位、雷达噪声、麦轮动力学），两者**不可直接比数值**，
> 只能看趋势。**同场同图同起终点的严格对照见第 9 节**（含 DWB 三档配置与 **MPPI**，五方法各 15 次）。

- 训练过程：50 万步可行性版本约 308 s 跑到成功率达 ~0.87；200 万步版本在 ~90 万步达峰、
  于 120 万步早停。
- 完整数据与讨论见 [`results/RESULTS.md`](results/RESULTS.md)；
  与 DWB/MPPI 的对照口径见 [`compare_with_dwb.md`](compare_with_dwb.md)。
- ⚠️ 这是**轻量理想环境**下的结果，与 Gazebo 的 DWB 不可直接比较，
  只能作趋势性对照（见 `compare_with_dwb.md` 的"诚实标注"）。

## 7. 常见问题

- **训练成功率长时间不涨**：先跑 `python verify_env.py` 确认运动学与激光正确；
  再考虑加大 `ent_coef`（增强探索）或放宽 `max_steps`。
- **评估性能远低于训练**：几乎一定是没加载（或加载错了）`VecNormalize` 统计。
- **标准库 venv 创建失败**：`install.sh` 已自动回退到 `virtualenv`；也可手动
  `pip install --user virtualenv && python3 -m virtualenv .venv`。

## 8. 与"可行性先导实验"的关系

- 先导实验（`rm_nav_ws/开题报告材料/01_先导实验报告.md`）证明了**技术路线可行**：
  Gazebo + 2D 激光 + AMCL + Nav2（NavFn + DWB）完成 A→B 自主导航，
  并给出了统一评价体系（成功率、到达时间、路径长度、定位偏差等）。
- 本目录是**其后续**：把"局部避障"这一环换成学习型策略（PPO），
  在**可控、可复现、可上万次重复**的轻量环境里做方法与参数研究，
  为后续"同场部署到 Gazebo 与 DWB 严格对照"提供基础。
- 先导实验识别的天然切入点——**动态/对抗环境下的局部避障**——正是本目录聚焦的问题。


## 9. 层次二：同场部署到 Gazebo（PPO vs Nav2/DWB vs Nav2/MPPI）—— 已完成

把 PPO 策略封装成 ROS 2 节点，在 **RMUA19 Gazebo 场地**（8.4×5.4 m，4 围墙 + 7 木箱）
上与 Nav2/DWB 在**同一组起终点**下对照，**每方法 15 次（5 场景 × 3 次）**；
为消除"把麦轮全向底盘当差速车跑"的不公平，DWB 另跑了两个变体（① 只恢复横移；② 再对齐合速度包络 `max_speed_xy = 0.8√2`），
并**追加第二个经典局部规划器 MPPI**（`nav2_mppi_controller::MPPIController`，`motion_model: Omni`），
故共 **5 个方法配置 × 15 = 75 次运行**，全部叠画在同一张轨迹图上
（`results_gazebo/figures/overlay_scenarios.png`：DWB 差速 橙 / PPO 蓝 / DWB 全向 绿 / DWB 全向+合速度匹配 红 / **MPPI 全向 紫**）。

| 指标 | Nav2/DWB（差速，原配置） | PPO（学习型） | Nav2/DWB（全向） | Nav2/DWB（全向+合速度匹配） | **Nav2/MPPI（全向）** |
|---|---|---|---|---|---|
| 成功率 | **93.3 %** | 73.3 % | **93.3 %** | **100.0 %** | **100.0 %** |
| 碰撞率 | **6.7 %** | 26.7 % | **6.7 %** | **0.0 %** | **0.0 %** |
| 平均导航时间 (s) | 18.91 | 18.65 | 19.76 | **18.13** | 19.04 |
| 平均路径长度 (m) | 8.45 | 9.32 | **8.29** | 8.35 | 8.53 |
| 平均最小障碍距离 (m) | 0.218 | 0.274 | 0.239 | 0.239 | **0.326** |

> 第 3、4 列是**公平性对照**：原 Nav2 配置把麦轮全向底盘当差速车跑（横移被 100 % 禁用），
> ① 把横移能力还回去（控制器 + AMCL 成套改）后**成功率/碰撞率完全不变**（93.3 % / 6.7 %）；
> ② 再把合速度上限对齐训练环境（`max_speed_xy: 0.8 → 1.131`）后是 15/15 成功、0 碰撞、平均 18.13 s（五个配置里最快）。
> → **结论方向不变（"经典栈更可靠"不是配置不公平造成的）**；
> 但 ② 的 93.3 % → 100.0 % 差异是**单次边界样本**（两次碰撞分别落在 `B2A_r1` / `bottom_r2`，每场景 N=3），
> 不足以声称"包络匹配带来系统性改善"（详见 `results_gazebo/RESULTS_GAZEBO.md` 第 2.2 节）。
>
> **第 5 列 MPPI（2026-10-14 追加）**：这是**第二个经典局部规划器**，用来回答
> "换掉 DWB 结论是否还成立"。结果 **15/15 成功、0 碰撞、0 超时**，平均 19.04 s / 8.53 m，
> **平均最小离障 0.326 m 为全场最高**（逐次最低 0.121 m，从未接近碰撞）——
> 即**换成 MPPI 后"经典栈更可靠"的结论同样成立**（PPO 仍只有 73.3 %）；
> MPPI 与 DWB 的差别是"更保守、略慢"，不是可靠性差别。
> ⚠️ MPPI 无 `max_speed_xy`（只有逐轴 ±0.8 → 合速度 ≤ 1.131 m/s），其**正确对照对象是第 4 列
> `dwb_holo_matched`**，不是差速 `dwb`；且不能由 15/15 vs 15/15 断言"MPPI 优于 DWB"。

- 代码与用法：`gazebo/`（见 `gazebo/README.md`）
- 详细结果与**诚实标注**：`results_gazebo/RESULTS_GAZEBO.md`
- 图：`results_gazebo/figures/overlay_scenarios.png`（**五方法**轨迹叠图：DWB 差速 橙 / PPO 蓝 / DWB 全向 绿 / DWB 全向+合速度匹配 红 / MPPI 全向 紫）、
  `metrics_compare.png`、`gazebo_gui.png`（场地实景）、`gazebo_ppo_snapshots.png`（策略实时导航 4 帧）

**结论（趋势性）**：经典栈更可靠（**4 个经典配置 93.3 % / 93.3 % / 100 % / 100 %（MPPI）** vs PPO 73.3 %）；
学习型策略更保守（平均离障 0.274 m > DWB 的 0.218–0.239 m），而 **MPPI 最保守（0.326 m）也最慢**；
只统计**成功运行**时 PPO 反而更快（14.29 s vs 18.87–19.04 s）但路径更长（11.15 m vs 8.42–8.53 m）。
PPO 的失败全部集中在 `top`（"右上角出发"）场景（3/3 失败）；但用**部署所用的同一个策略**做 2D 对照，
同一起终点下 `top` **5/5 成功**，说明 Gazebo 里 0/3 的根因是
**该环境碰撞不终止（策略没学过"贴障后脱困"）**，属**部署侧缺失**，不应记作策略泛化能力不足
（详见 `results_gazebo/RESULTS_GAZEBO.md` 第 3.1 节）。

**最重要的诚实标注**：训练时激光量的是"到**膨胀机器人半径后**障碍的距离"，
而 Gazebo 激光量的是**障碍真实表面**，两者差 0.30 m；该差异**无法**从原始激光端到端还原，
因此部署节点用**已知静态地图 + 里程计**重建训练同口径的观测
（即"静态地图 + 学习型局部策略"，而非纯激光端到端；DWB 同样依赖静态地图，依赖是对称的）。
纯激光端到端部署（`obs_source:=scan`）在本实验中**未能成功**——这正是 sim-to-sim gap 的直接证据。

