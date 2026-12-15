# 实验数据总索引（唯一实体位置）

> **2026-10-17 归并**：此前结果数据散落在 `中期答辩/`、`路线B_学习型对照/results*/`、`~/repeat_exp/repeat_results*/`
> 三处（还有若干同名副本）。现全部移入本目录，**数据实体只此一份**；旧位置只保留少量**符号链接**
> （供 `analyze_gazebo.py` / `lateral_stats.py` / `run_repeat.sh` 等按默认路径读写），链接指向的就是这里的目录。
>
> 文档里的数据路径（报告 §3.4/§7.3、`重复性实验/README.md`、`README_实验总览与文件索引.md` 第八节、
> `工作记录_完整复现指南.md` 4.7/第 10 步）均已同步改到本目录。

## 0. 一览

| 子目录 | 内容 | 关联章节 |
|---|---|---|
| `先导实验数据/` | 先导 1 次 A→B：报告（md/docx）、`数据/`（轨迹 CSV、指标 JSON、距离时序）、`日志/`（sim/nav 等 4 份） | 报告 3.2 节、图 1–4 |
| `重复性实验/` | 固定 A→B 的全部批次（官方 15 次、独立复现 15 次、本次 10 次、试跑 2 次、早期零散）+ 汇总表 + 两张图 + 批跑日志 | 报告 3.4 节（§3.4.1–§3.4.6）、PPT 第 9 页 |
| `路线B_学习型对照结果/` | `results/`（2D 环境 100 种子评测）、`results_best/`、`results_field*/`、`results_gazebo/`（五方法同场 75 次）、`models/`、`logs/` | 报告 3.1、3.3 节、图 5–12 |
| `路线B_DRL对照快照结果/` | 中期提交时的旧版 100 种子评测快照（`eval_metrics.csv` 等，与 `results/` 不是同一代文件） | 报告 §7.3 引用 |
| `图/` | 报告与 PPT 的 14 张插图（图1–图14）；`build_docs.py` 直接从这里取图 | 全文 |
| `重复性实验/工作目录_下一次运行/` | `~/repeat_exp/repeat_results` 符号链接的落点；下次批跑的产物写这里（不覆盖历史批次） | — |

## 1. 重复性实验（固定 A→B，脚本化）

| 批次目录 | 时间 | N | 成功率 | 终点误差 (m) | 路径 (m) | 导航时间 (s) | 备注 |
|---|---|---|---|---|---|---|---|
| `原始数据/`（A2B_n01..n15 + `.out`） | 2026-10-14 18:02–18:27 | 15 | 15/15 = 100 %，Wilson [79.6 %, 100 %] | 0.147 ± 0.029 | 8.297 ± 0.207 | 13.36 ± 1.28（全样本） | 官方批次；含离障/碰撞（0 碰撞）；汇总见同级 `成功率统计表.csv`、`统计摘要.csv`、`指标分布图.png`、`轨迹叠图.png`、`批跑日志.log` |
| `复现批次_20261017/` | 2026-10-17 | 15 | 15/15 = 100 %，Wilson [79.6 %, 100 %] | 0.145 ± 0.036 | 8.387 ± 0.051 | 13.23 ± 0.50 | 独立实现（`run_repeat.sh` + `record_trajectory.py` + `metrics_from_traj.py`）；无离障模块；run 8 开头缺 0.44 m 已修正并做 n=14 敏感性；UDP 传输 |
| `批次_20261017_n10/` | 2026-10-17 21:28 | 10 | 10/10 = 100 %，Wilson [72.3 %, 100 %] | 0.151 ± 0.038 | 8.367 ± 0.047 | 13.575 ± 0.435 | 同一独立实现的追加批次；6/10 进入 0.15 m（0.15 m 严于 Nav2 的 0.25 m 停车容差） |
| `试跑2次_20261017/` | 2026-10-17 | 2 | 2/2 | — | — | — | 正式批跑前的冒烟 |
| `早期零散/` | 2026-10-17 | 1 / 3 / 9 | 全部成功 | — | — | — | 调试阶段的零散批次 + `repeat_n*.log`（含一次默认 SHM 传输的失败尝试，仅作排障记录） |

**口径警示（与报告 §3.4.4、§8.3 一致）**：`动作返回 SUCCEEDED`（0.25 m）≠ `进入 0.15 m`；离障只作同口径相对比较；
两批 15 次都 0 失败，合并 30/30 时 Wilson 下界只从 79.6 % 升到 88.6 %，不能当作"成功率提升"。

## 2. 五方法同场对照（`路线B_学习型对照结果/results_gazebo/`）

- `per_run.csv`：**75 行**（5 方法 × 15 次），逐次指标；`summary.json`：分方法/分场景聚合。
- `COMPARISON.md` / `RESULTS_GAZEBO.md`：对照表与诊断结论；`figures/`：轨迹叠图、指标对比、Gazebo 实景、策略 4 帧、2D 诊断。
- 方法目录：`dwb/`、`ppo/`、`dwb_holo/`、`dwb_holo_matched/`、`mppi/`，另有反例 `dwb_holo_diffamcl/`、`diagnose_2d.json`。
- 与 `中期答辩/路线B_DRL对照/results_gazebo/` 曾有一份只含汇总文件的副本（`per_run.csv` md5 `4fdb2159…` 相同），
  归并时已删除副本，**只保留这一份原始逐轮数据**。

## 3. 训练与实车/场地评测

| 目录 | 内容 |
|---|---|
| `路线B_学习型对照结果/results/` | 2D 环境 100 固定种子：`eval_results.csv`、`eval_trajectories.npz`、`figures/`、`RESULTS.md` |
| `…/results_best/` | 训练中期最优模型对应的评测结果 |
| `…/results_field/`、`results_field_real/`、`results_field_real_best/` | RMUA19 场地环境（仿真/实车参数）评测 |
| `…/models/`、`…/logs/` | PPO 模型（`best_model.zip`、`ppo_omnidirectional_final.zip`、`vec_normalize_best.pkl`、`field*/`）与 TensorBoard 训练日志 |
| `路线B_DRL对照快照结果/results/` | 中期提交时的旧版评测（`eval_metrics.csv`、`eval_summary.json`、若干 PNG），**与上面不是同一代文件，勿混用** |

## 4. 符号链接（旧路径仍可访问，但不占空间）

| 旧路径 | 指向 |
|---|---|
| `路线B_学习型对照/results`、`results_best`、`results_field`、`results_field_real`、`results_field_real_best`、`results_gazebo`、`models`、`logs` | `实验数据/路线B_学习型对照结果/…` |
| `中期答辩/路线B_DRL对照/results`、`results_gazebo` | `实验数据/路线B_DRL对照快照结果/results`、`实验数据/路线B_学习型对照结果/results_gazebo` |
| `~/repeat_exp/repeat_results` | `实验数据/重复性实验/工作目录_下一次运行` |

`中期答辩/图/`、`中期答辩/先导实验数据/`、`中期答辩/重复性实验/{原始数据,复现批次_20261017,批次_20261017_n10,…}`
**已不存在**（实体已移入本目录），文档路径已同步更新；`中期答辩/重复性实验/` 只保留脚本与 `README.md`。

## 5. 复现命令

```bash
# ① 官方批跑（run_repeat_ab.sh）：产物默认写入 实验数据/重复性实验/
cd /home/ubuntu22/stand_up_v2/中期答辩/重复性实验
bash run_repeat_ab.sh 15 && python3 summarize_repeat.py

# ② 独立实现（run_repeat.sh）：产物写入符号链接落点（工作目录_下一次运行/）
cd ~/repeat_exp && FASTDDS_BUILTIN_TRANSPORTS=UDPv4 bash run_repeat.sh 15

# ③ 重建报告/讲稿/PPT（图片与统计摘要都从本目录读）
cd /home/ubuntu22/stand_up_v2/中期答辩
../路线B_学习型对照/.venv/bin/python build_docs.py && bash export_pdf.sh
```

> ⚠️ `run_repeat.sh` / `run_repeat_ab.sh` 每次运行都会**覆盖**输出目录里的 `repeat_results/`、`summary.csv`；
> 新批次请先改名归档（参照上面的日期命名），不要直接重跑到历史批次目录里。
