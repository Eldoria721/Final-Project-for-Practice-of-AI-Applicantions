#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 Nav2 DWB 参数文件生成"MPPI（全向）"变体，用于**经典局部规划器之间**的对照。

## 为什么要做这个

`compare_with_dwb.md` 的目标是回答"学习型方法相比经典局部规划器（**DWB/MPPI**）强在哪、弱在哪"。
此前同场部署只跑了 DWB（差速 / 全向 / 全向+合速度匹配）与 PPO，**MPPI 一次都没跑过**，
"与 MPPI 对照"是本实验最大的空白。本脚本生成 MPPI 变体，供 `run_all_scenarios.sh` 复用同一套驱动/指标。

## 生成的变体

| 文件 | 相对原型改了什么 |
| --- | --- |
| `nav2_params_mppi.yaml` | ① 与 `nav2_params_holo.yaml` 相同的"恢复横移 + AMCL 换 `OmniMotionModel`"补丁；② 把 `FollowPath` 从 DWB 整块换成 MPPI（`nav2_mppi_controller::MPPIController`，`motion_model: Omni`）；③ `min_y_velocity_threshold: 0.5 → 0.05`（否则 <0.5 m/s 的横移会被当成静止） |

### 速度包络口径（务必写进报告）

MPPI **没有** `max_speed_xy` 这类"合速度"参数，它只按轴约束（`vx_max` / `vx_min` / `vy_max` / `wz_max`）。
本变体取 `vx/vy = ±0.8`，故**合速度上限自然等于 0.8√2 = 1.131 m/s**——
这与训练环境（`vx`、`vy` 各自独立限幅 0.8）**完全同口径**，
也与 `nav2_params_holo_matched.yaml`（`max_speed_xy = 1.131`）等价。
因此 MPPI 的**正确对照对象是 `dwb_holo_matched`**，而不是 `dwb_holo`（后者合速度被压到 0.8）。

### MPPI 参数来源（可复核）

参数名与 critic 名**不是凭记忆写的**，而是从本机已安装的 Humble 版动态库提取并逐项核对：

    strings -a /opt/ros/humble/lib/libmppi_controller.so | grep -E '^(time_steps|model_dt|batch_size|...)'
    strings -a /opt/ros/humble/lib/libmppi_critics.so   | grep -E '^(cost_power|cost_weight|critical_cost|...)'

critic 集合与权重采用 **Nav2 官方默认**（`ConstraintCritic / CostCritic / GoalCritic / GoalAngleCritic /
PathAlignCritic / PathFollowCritic / PathAngleCritic / PreferForwardCritic`），
**未针对本场地调参**——这样"MPPI 表现如何"才是开箱即用的经典基线，而不是被调过的对手。
唯一两处偏离官方默认，都是本工程的**硬约束**，已在注释里写明原因：

1. `CostCritic.consider_footprint: false`（官方默认 `true`）：本工程 costmap 用圆形 `robot_radius = 0.30`，
   用 `true` 会让 `controller_server` 在 configure 阶段直接 FATAL
   （`no robot footprint provided in the costmap`，2026-10-14 冒烟测试实测）；
2. `batch_size: 2000`（官方默认 1000）：本机 20 核，加大采样量是官方推荐方向。

用法：
    python3 gazebo/make_mppi_params.py \\
        --base ~/rm_nav_ws/src/rmua19_nav/config/nav2_params.yaml --outdir gazebo
"""

from __future__ import annotations

import argparse
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_holonomic_params import HOLO_PATCHES, apply, patch_key, write_variant  # noqa: E402

# 控制器侧的额外补丁（除"横移 + AMCL"之外）
MPPI_PATCHES = [
    ("min_y_velocity_threshold", "0.05", "否则 <0.5 m/s 的横移会被当成静止"),
]

# -----------------------------------------------------------------------------
# MPPI 的 FollowPath 整块（替换原 DWB 的 FollowPath 块）
# -----------------------------------------------------------------------------
MPPI_FOLLOWPATH = """\
    # ---------------------------------------------------------------------
    # MPPI（Model Predictive Path Integral）局部控制器
    #   由 gazebo/make_mppi_params.py 生成；参数名/critic 名已按本机 Humble 版
    #   nav2_mppi_controller 的符号表逐项核对（见脚本 docstring）。
    #   速度包络：vx/vy 各 ±0.8 → 合速度上限 0.8√2 = 1.131 m/s（与训练环境同口径）
    # ---------------------------------------------------------------------
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      # --- 采样与积分 ---
      time_steps: 56            # 每条候选轨迹的步数
      model_dt: 0.05            # 积分步长 → 预测时域 56 x 0.05 = 2.8 s
      batch_size: 2000          # 每控制周期采样轨迹数（官方默认 1000；本机 20 核故加大）
      iteration_count: 1        # MPPI 迭代次数（官方建议保持 1，靠增大 batch 提升）
      # --- 采样噪声标准差 ---
      vx_std: 0.2
      vy_std: 0.2
      wz_std: 0.4
      # --- 速度约束（★ 全向：vx/vy 各自限幅，与训练环境口径一致） ---
      vx_max: 0.8
      vx_min: -0.8
      vy_max: 0.8
      wz_max: 1.8
      # --- 代价与优化 ---
      temperature: 0.3
      gamma: 0.015
      prune_distance: 1.7
      transform_tolerance: 0.1
      motion_model: "Omni"      # ★ 麦轮全向底盘（可选 DiffDrive / Ackermann）
      visualize: false
      TrajectoryVisualizer:
        trajectory_step: 5      # 可视化抽样步长（本实验 headless，仅占位）
        time_step: 3
      # --- critics：Nav2 官方默认集合与权重，未针对本场地调参 ---
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic"]
      ConstraintCritic:
        enabled: true
        cost_power: 1
        cost_weight: 4.0
      CostCritic:
        enabled: true
        cost_power: 1
        cost_weight: 3.81
        critical_cost: 300.0
        # ★ 必须 false：本工程两个 costmap 都用圆形 robot_radius = 0.30（与指标口径一致），
        #   官方默认的 consider_footprint: true 会要求 costmap 提供 footprint，
        #   否则 controller_server 在 configure 阶段直接 FATAL：
        #   "Considering footprint in collision checking but no robot footprint provided in the costmap"
        #   （实测于 2026-10-14 的冒烟测试）。改成圆形口径同时也与 DWB 变体的碰撞判据对齐。
        consider_footprint: false
        collision_cost: 1000000.0
        near_goal_distance: 1.0
      GoalCritic:
        enabled: true
        cost_power: 1
        cost_weight: 5.0
        threshold_to_consider: 1.4
      GoalAngleCritic:
        enabled: true
        cost_power: 1
        cost_weight: 3.0
        threshold_to_consider: 0.5
      PathAlignCritic:
        enabled: true
        cost_power: 1
        cost_weight: 14.0
        max_path_occupancy_ratio: 0.05
        trajectory_point_step: 4
        threshold_to_consider: 0.5
        offset_from_furthest: 20
        use_path_orientations: false
      PathFollowCritic:
        enabled: true
        cost_power: 1
        cost_weight: 5.0
        offset_from_furthest: 5
        threshold_to_consider: 1.4
      PathAngleCritic:
        enabled: true
        cost_power: 1
        cost_weight: 2.0
        offset_from_furthest: 4
        threshold_to_consider: 0.5
        max_angle_to_furthest: 1.0
        mode: 0
      PreferForwardCritic:
        enabled: true
        cost_power: 1
        cost_weight: 5.0
        threshold_to_consider: 0.5
"""



def replace_followpath(text: str, new_block: str) -> str:
    """把 `controller_server` 段里 4 空格缩进的 `FollowPath:` 整块换成 new_block。

    块的范围 = `FollowPath:` 行（连同紧邻上方的缩进注释）→ 下一个缩进 < 4 的非空行（即下一个顶层键）。
    """
    lines = text.splitlines(keepends=True)
    starts = [i for i, ln in enumerate(lines) if ln.rstrip() == "    FollowPath:"]
    if len(starts) != 1:
        raise SystemExit(f"[错误] 期望文件中恰好有 1 个 `    FollowPath:`，实际 {len(starts)} 个")
    start = starts[0]
    # 向上吃掉紧邻的 4 空格缩进注释（如 "    # DWB parameters"）
    while start > 0 and re.match(r"^    #", lines[start - 1]):
        start -= 1
    end = starts[0] + 1          # 块尾（不含）
    while end < len(lines):
        ln = lines[end]
        if not ln.strip():                                   # 块内空行
            end += 1
            continue
        if len(ln) - len(ln.lstrip()) >= 4:                  # 仍是 FollowPath 的子键
            end += 1
            continue
        break                                                # 遇到下一个顶层键
    return "".join(lines[:start]) + new_block + "".join(lines[end:])


def main() -> int:
    ap = argparse.ArgumentParser(description="生成 MPPI（全向）Nav2 参数变体")
    ap.add_argument("--base",
                    default=os.path.expanduser(
                        "~/rm_nav_ws/src/rmua19_nav/config/nav2_params.yaml"),
                    help="原型参数文件（DWB 差速配置）")
    ap.add_argument("--outdir", default="gazebo", help="输出目录")
    args = ap.parse_args()

    if not os.path.exists(args.base):
        print(f"[错误] 找不到原型参数文件：{args.base}")
        return 1

    base_text = open(args.base, encoding="utf-8").read()

    # 1) 先打"恢复横移 + AMCL 换全向模型"的补丁（与 nav2_params_holo.yaml 同一套，避免"半套配置"陷阱）
    holo_text = apply(base_text, HOLO_PATCHES)
    # 2) 再打控制器侧补丁（min_y_velocity_threshold）
    mppi_text = apply(holo_text, MPPI_PATCHES)
    # 3) 最后把 DWB 的 FollowPath 整块换成 MPPI
    mppi_text = replace_followpath(mppi_text, MPPI_FOLLOWPATH)

    if 'plugin: "nav2_mppi_controller::MPPIController"' not in mppi_text:
        print("[错误] 替换后未找到 MPPI 插件行")
        return 1
    if "dwb_core::DWBLocalPlanner" in mppi_text:
        print("[错误] 替换后仍残留 DWB 插件名")
        return 1

    os.makedirs(args.outdir, exist_ok=True)
    write_variant(mppi_text,
                  os.path.join(args.outdir, "nav2_params_mppi.yaml"),
                  "MPPI（全向）参数：恢复横移 + AMCL 换 OmniMotionModel + FollowPath 换成 MPPI",
                  HOLO_PATCHES + MPPI_PATCHES,
                  diff_from=base_text, base_path=args.base)

    print("\n完成。跑法（与 DWB 变体同一套批量脚本，见 run_all_scenarios.sh 的 METHODS=mppi）：")
    print("  bash gazebo/run_all_scenarios.sh 3 dummy results_gazebo mppi")
    print("  # 或单次：NAV2_PARAMS=$PWD/gazebo/nav2_params_mppi.yaml \\")
    print("  #          bash gazebo/run_dwb_gazebo.sh -3.5 -2.0 3.5 2.0 /tmp/mppi A2B mppi")
    print("\n注意口径：MPPI 无 max_speed_xy，本变体 vx/vy 各 ±0.8 → 合速度 ≤ 1.131 m/s，")
    print("          与训练环境同口径，故正确对照对象是 dwb_holo_matched（而非 dwb_holo）。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

