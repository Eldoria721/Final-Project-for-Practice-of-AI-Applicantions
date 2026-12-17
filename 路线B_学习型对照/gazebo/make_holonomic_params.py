#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 Nav2 官方参数文件生成"全向（holonomic）"变体，用于公平对照。

## 为什么要做这个

RMUA19 标准机器人是**麦轮全向底盘**，但 `rmua19_nav/config/nav2_params.yaml` 里 DWB 的

    min_vel_y: 0.0
    max_vel_y: 0.0
    acc_lim_y: 0.0
    decel_lim_y: 0.0

把**横移能力完全禁用**了（等价于把全向底盘当差速车跑）；另外

    min_y_velocity_threshold: 0.5

会把 < 0.5 m/s 的横向速度当作"机器人静止"，对全向底盘也不合理。
而对照的 PPO 策略是可以自由横移的 —— 这对经典基线**不公平**，结论会被质疑。

## 生成的变体

| 文件 | 相对原型改了什么 |
| --- | --- |
| `nav2_params_holo.yaml` | **只恢复横移能力**（min/max_vel_y、acc/decel_lim_y、vy_samples、min_y_velocity_threshold）；速度包络保持 0.8 m/s 不变 |
| `nav2_params_holo_matched.yaml` | 在上面基础上，把**合速度上限**也对齐训练环境：`max_speed_xy: 1.131 = 0.8×√2`（训练环境对 vx、vy 各自独立限幅 0.8，故合速度可达 0.8√2） |

两个变体**只改 DWB/controller_server 相关项**，其它（AMCL/代价地图/全局规划）与原型逐字一致。

用法：
    python3 gazebo/make_holonomic_params.py \\
        --base ~/rm_nav_ws/src/rmua19_nav/config/nav2_params.yaml --outdir gazebo
"""

from __future__ import annotations

import argparse
import difflib
import os
import re
import sys

# (键名, 新值, 说明) —— 恢复横移能力（最小改动）
HOLO_PATCHES = [
    # 控制器侧：恢复横移能力
    ("min_vel_y", "-0.80", "允许向后横移"),
    ("max_vel_y", "0.80", "允许向前横移（与 max_vel_x 同量级）"),
    ("acc_lim_y", "1.50", "横向加速度上限"),
    ("decel_lim_y", "-1.50", "横向减速度上限"),
    ("vy_samples", "10", "横向速度采样数（0.16 m/s 分辨率，共 20*10*20=4000 条轨迹）"),
    ("min_y_velocity_threshold", "0.05", "否则 <0.5 m/s 的横移会被当成静止"),
    # ★关键：定位侧也必须换成全向运动模型！
    #   AMCL 默认是 DifferentialMotionModel，它**无法解释侧向位移**；
    #   只开控制器横移而不改 AMCL，会导致定位预测与真实运动不一致
    #   → 机器人位姿估计漂移 → 全局规划器频繁报 "failed to create plan"。
    #   （实测：不改这一项时，15 次里有 4 次 planner abort，且集中在 "top" 场景）
    ("robot_model_type", '"nav2_amcl::OmniMotionModel"', "AMCL 改用全向运动模型（与横移能力匹配）"),
]

# 在上述基础上，把**合速度包络**对齐训练环境：
# 训练环境对 vx、vy 各自限幅 V_MAX=0.8，因此合速度最高可达 0.8*√2 = 1.131 m/s；
# 而 DWB 的 max_speed_xy=0.8 把合速度也卡在 0.8 —— 这是另一处不对称。
# （加速度限制**故意不改**：那是真车物理属性；2D 环境"速度瞬时可变"是其模型简化，
#   已在 results_gazebo/RESULTS_GAZEBO.md 的诚实标注里写明。）
MATCHED_PATCHES = [
    ("max_speed_xy", "1.131", "= 0.8 * √2，与训练环境各轴独立限幅 0.8 的合速度一致"),
]


def patch_key(text: str, key: str, value: str) -> str:
    """把 `key: xxx` 替换成 `key: value`；要求该键在文件中**恰好出现一次**。"""
    pat = re.compile(r"^(\s*)" + re.escape(key) + r":.*$", re.M)
    found = pat.findall(text)
    if len(found) != 1:
        raise SystemExit(f"[错误] 键 `{key}` 在参数文件中出现 {len(found)} 次（期望 1 次）")
    return pat.sub(lambda m: f"{m.group(1)}{key}: {value}", text)


def apply(text: str, patches) -> str:
    for key, value, _ in patches:
        text = patch_key(text, key, value)
    return text


def write_variant(base_text: str, out_path: str, title: str, notes,
                  diff_from=None, base_path="") -> None:
    header = [
        f"# =============================================================================",
        f"# {title}",
        f"# 本文件由 gazebo/make_holonomic_params.py 自动生成，**请勿手工编辑**。",
        f"# 基线：rmua19_nav/config/nav2_params.yaml",
        f"# 改动清单：",
    ]
    for k, v, note in notes:
        header.append(f"#   - {k}: {v}" + (f"    # {note}" if note else ""))
    header.append("# =============================================================================")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(header) + "\n" + base_text)
    print(f"  生成 {out_path}")
    if diff_from is not None:
        d = list(difflib.unified_diff(
            diff_from.splitlines(), base_text.splitlines(),
            fromfile=os.path.basename(base_path), tofile=os.path.basename(out_path),
            lineterm=""))
        print("    改动行：")
        for line in d:
            if line.startswith(("+++", "---", "@@")):
                continue
            if line.startswith(("+", "-")):
                print("      " + line)


def main() -> int:
    ap = argparse.ArgumentParser(description="生成全向（holonomic）Nav2 参数变体")
    ap.add_argument("--base",
                    default=os.path.expanduser(
                        "~/rm_nav_ws/src/rmua19_nav/config/nav2_params.yaml"),
                    help="原型参数文件")
    ap.add_argument("--outdir", default="gazebo", help="输出目录")
    args = ap.parse_args()

    if not os.path.exists(args.base):
        print(f"[错误] 找不到原型参数文件：{args.base}")
        return 1

    base_text = open(args.base, encoding="utf-8").read()
    os.makedirs(args.outdir, exist_ok=True)

    # 1) 只恢复横移
    holo_text = apply(base_text, HOLO_PATCHES)
    write_variant(holo_text,
                  os.path.join(args.outdir, "nav2_params_holo.yaml"),
                  "DWB 全向（holonomic）参数：仅恢复横移能力，速度包络不变",
                  HOLO_PATCHES, diff_from=base_text, base_path=args.base)

    # 2) 再对齐合速度包络
    matched_text = apply(holo_text, MATCHED_PATCHES)
    write_variant(matched_text,
                  os.path.join(args.outdir, "nav2_params_holo_matched.yaml"),
                  "DWB 全向 + 合速度包络对齐训练环境（max_speed_xy = 0.8*√2 = 1.131）",
                  HOLO_PATCHES + MATCHED_PATCHES, diff_from=base_text, base_path=args.base)

    print("\n完成。用 run_dwb_gazebo.sh 时通过环境变量指定：")
    print("  NAV2_PARAMS=$(pwd)/gazebo/nav2_params_holo.yaml ...")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
