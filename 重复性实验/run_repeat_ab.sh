#!/usr/bin/env bash
# =============================================================================
# 重复性实验：固定 A(-3.5, -2.0) → B(3.5, 2.0)，重复跑 N 次（默认 15）。
#
# 目的：弥补先导实验"样本量 = 1"的局限，给出成功率的置信区间、
#       到达时间与终点误差的均值 ± 标准差，并画出分布图。
#
# 与先导实验的口径一致性（重要，报告里必须声明）：
#   * 启动脚本：复用 `路线B_学习型对照/gazebo/sim_field.launch.py`
#     ——它与 `rmua19_nav/sim.launch.py` **同源**（同样修掉 4 个环境缺陷），
#       唯一差别是把出生位姿参数化、并支持 `gui:=false` 无头运行；
#   * 导航栈：`ros2 launch rmua19_nav navigation.launch.py`，**不覆盖参数文件**
#     → 用的就是 rmua19_nav 默认的 `config/nav2_params.yaml`（差速 DWB + AMCL），
#       与先导实验完全一致（即"路线 A 原配置"，不含全向/MPPI 变体）；
#   * 起终点：与先导实验相同 A(-3.5,-2.0) → B(3.5,2.0)，yaw 均为 0；
#   * 每次跑前 `pkill` 清场并重启仿真，等价于"复位重跑"。
#
# 用法：
#   bash run_repeat_ab.sh            # 15 次
#   bash run_repeat_ab.sh 12         # 12 次
#   bash run_repeat_ab.sh 15 /path/to/outroot
#
# 产出：<outroot>/原始数据/A2B_n01..nNN/{dwb_status.json, dwb_traj.csv, 日志}
#       <outroot>/原始数据/A2B_nNN.out（本次运行的完整 stdout）
# =============================================================================
set +e

N=${1:-15}
HERE=$(cd "$(dirname "$(realpath "$0")")" && pwd)
REPO=$(cd "$HERE/.." && pwd)                                  # 仓库根目录
OUTROOT=${2:-$REPO/实验数据/重复性实验}
PROJ=$REPO/路线B_学习型对照
RUNNER="$PROJ/gazebo/run_dwb_gazebo.sh"
AX=-3.5; AY=-2.0; BX=3.5; BY=2.0

mkdir -p "$OUTROOT/原始数据"
cd "$PROJ" || exit 1

echo "=== 重复性实验：A($AX,$AY) -> B($BX,$BY)，共 $N 次 ==="
echo "runner=$RUNNER"
echo "outroot=$OUTROOT"
echo "start=$(date '+%F %T')"

for i in $(seq 1 "$N"); do
  RID=$(printf 'n%02d' "$i")
  D="$OUTROOT/原始数据/A2B_$RID"
  mkdir -p "$D"
  echo ">>> [$RID] $(date '+%F %T') 开始"
  bash "$RUNNER" "$AX" "$AY" "$BX" "$BY" "$D" dwb > "$D.out" 2>&1
  ST=$(cat "$D/dwb_status.json" 2>/dev/null || echo '(no status)')
  echo "    [$RID] $(date '+%F %T') -> $ST"
done

echo "=== 全部完成 $(date '+%F %T') ==="
echo "下一步：python3 summarize_repeat.py --root $OUTROOT"
