# 路线 B 实验结果（PPO 端到端局部避障策略）

> 环境：本目录 `env/omnidirectional_nav.py`（10×10 m、64 束激光、8 静态 + 3 动态障碍）。
> 算法：stable-baselines3 PPO(MlpPolicy)，8 并行环境，`VecNormalize(norm_obs, norm_reward, clip_obs=10)`。
> 评测：**100 个固定随机种子**（0–99）场景，确定性策略，五项指标口径与 DWB 对齐（见 `../compare_with_dwb.md`）。

## 1. 训练过程

| 运行 | 目标步数 | 实际步数 | 用时 | 吞吐 | 结束原因 |
|---|---|---|---|---|---|
| 可行性验证 | 500,000 | 500,000 | 307.7 s | ~1625 steps/s | 跑满 |
| 正式结果 | 2,000,000 | 1,200,000 | 748.7 s | ~2671 steps/s | 早停（连续 6 次评估无提升） |

- 训练曲线：`logs/ppo_omninav_500k_1/`、`logs/ppo_omninav_2M_1/`，可 `tensorboard --logdir logs` 查看
  （`rollout/ep_rew_mean`、`rollout/success_rate`、`eval/success_rate`）。
- 500 万步版本在约 30 万步后 `success_rate` 快速上升（0.03 → 0.6+），50 万步结束时
  训练期 `success_rate ≈ 0.87`。
- 200 万步版本在约 90 万步达到评估奖励峰值后进入平台期，故在 120 万步早停。

## 2. 五项指标（100 个固定种子，确定性策略）

| 指标 | 500k 最优模型 | 2M 最优模型（评估选择） | **2M 最终模型（推荐）** |
|---|---|---|---|
| 成功率 | 90.0 % | 88.0 % | **93.0 %** |
| 平均导航时间 (s) | 9.27 | 7.63 | **7.22** |
| 平均路径长度 (m) | 8.65 | 8.06 | **8.19** |
| 碰撞率 | 7.0 % | 10.0 % | **5.0 %** |
| 平均最小障碍距离 (m) | 0.874 | 0.876 | **0.900** |
| （超时率） | 3.0 % | 2.0 % | 2.0 % |
| （仅成功回合时间/路径） | 8.55 s / 8.20 m | 7.48 s / 8.13 m | 6.78 s / 7.80 m |

原始文件：

- 最终模型（推荐，即 `results/`）：`eval_results.csv`、`eval_summary.json`、`eval_trajectories.npz`、`figures/`
- 评估最优模型（`results_best/`）：同上（图为 `figures_best/`）

## 4. 图形素材（可直接放进报告）

| 文件 | 内容 | 建议放在报告哪一节 |
|---|---|---|
| `results/figures/training_curves.png` | 训练曲线（回合奖励 / 成功率 / 评估指标，两次训练对比） | 训练过程 |
| `results/figures/eval_summary.png` | 评测汇总（结果构成 + 时间/路径 + 安全裕度） | 实验结果 |
| `results/figures/env_render.png` | 环境俯视"截图"（机器人 + 64 束激光射线 + 障碍 + 轨迹） | 实验平台 / 环境 |
| `results/figures/trajectory_overview.png` | 代表性场景总览（成功/碰撞/超时各若干） | 结果分析 |
| `results/figures/traj_success_seed*.png` | 成功场景轨迹 | 结果分析（举例） |
| `results/figures/traj_collision_seed*.png` | 碰撞场景轨迹（动态障碍交汇） | 失败模式分析 |
| `results/figures/traj_timeout_seed*.png` | 超时场景轨迹（被逼停/绕圈） | 失败模式分析 |
| `results_best/figures_best/*` | EvalCallback 最优模型对应的一组图（对照） | 附录 |

> 生成命令：`python make_plots.py`（轨迹图）与 `python make_report_figures.py`（汇总图）。



1. **可行**：在纯 CPU 的轻量 2D 环境里，PPO 在 50 万步内即可学到成功率约 87–90% 的
   端到端避障策略；正式训练（早停于 120 万步）后 100 个固定种子上成功率达 **93%**，
   碰撞率 **5%**，平均最小障碍距离约 **0.9 m**（远大于 `safe_dist = 0.35 m`，说明策略
   总体倾向"提前绕开"而非贴障通过）。
2. **"最优模型" ≠ "最终模型"**：`EvalCallback` 用**仅 20 个 episode** 的均值奖励挑选
   `best_model`，选择噪声较大；在 100 个固定种子上的正式评测中，**最终模型（93%）反而
   优于评估最优模型（88%）**。这说明小样本选模型不可靠，正式对比应以更大评测集为准。
3. **失败模式**：碰撞（5%）主要发生在动态障碍迎面/侧向交汇时；超时（2%）表现为
   在目标点附近被动态障碍逼停或绕圈（见 `figures/traj_timeout_*.png`）。
4. **局限**：本环境为理想化模型（理想圆障碍、无传感器噪声、理想全向运动学），
   与 Gazebo/Nav2 存在 **sim-to-sim 差异**。**未做同场部署前，不得与 DWB/MPPI 下
   "谁更强"的严格结论**，只能作趋势性对照（见 `../compare_with_dwb.md`）。
   → **同场部署（层次二）已于 2026-10-12/14 完成**：在 RMUA19 Gazebo 同一张地图、同一组起终点上，
   与 **DWB（三档配置）** 及 **MPPI** 各跑 15 次（五方法共 75 次）；结果与诚实标注见
   [`../results_gazebo/RESULTS_GAZEBO.md`](../results_gazebo/RESULTS_GAZEBO.md)。
