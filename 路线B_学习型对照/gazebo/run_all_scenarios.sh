#!/usr/bin/env bash
# =============================================================================
# 同场对照实验：对每个场景、每种方法、每次重复，各跑一遍 Gazebo。
#   DWB / MPPI / PPO 使用**完全相同的**起点/终点，采集口径一致。
#
# 用法：
#   bash gazebo/run_all_scenarios.sh [repeats] [policy_npz] [outroot] [methods]
#   默认：repeats=3  policy=gazebo/policy_field.npz  outroot=results_gazebo  methods=dwb,ppo
#   methods 可取 dwb / mppi / ppo 的任意组合，如：
#     METHODS=dwb,ppo,mppi  → 三种经典/学习型方法
#   DWB / MPPI 侧的 Nav2 参数用环境变量指定（留空则用 rmua19_nav 默认的差速配置）：
#     NAV2_PARAMS=$PWD/gazebo/nav2_params_holo.yaml         DWB_DIR_NAME=dwb_holo  ...
#     MPPI_PARAMS=$PWD/gazebo/nav2_params_mppi.yaml         bash ... 3 dummy results_gazebo mppi
# =============================================================================
set +e
PROJ=$(cd "$(dirname "$(realpath "$0")")/.." && pwd)
cd "$PROJ" || exit 1

REPEATS=${1:-3}
POLICY=${2:-$PROJ/gazebo/policy_field.npz}
OUTROOT=${3:-$PROJ/results_gazebo}
METHODS=${4:-dwb,ppo}     # 可只跑一种方法，如 METHODS=dwb
# DWB 侧的输出目录名（用于区分"差速配置"/"全向"等变体），默认 dwb
DWB_DIR_NAME=${DWB_DIR_NAME:-dwb}
# MPPI 侧参数文件（不设 NAV2_PARAMS，避免与 DWB 的变量混淆）
MPPI_PARAMS=${MPPI_PARAMS:-$PROJ/gazebo/nav2_params_mppi.yaml}
echo "methods=$METHODS  dwb_dir=$DWB_DIR_NAME  nav2_params=${NAV2_PARAMS:-<默认>}  mppi_params=$MPPI_PARAMS"
mkdir -p "$OUTROOT/$DWB_DIR_NAME" "$OUTROOT/ppo" "$OUTROOT/mppi"

# 场景：name:sx:sy:gx:gy（起点与终点，map 系；均在校验过的自由区）
SCENARIOS=(
  "A2B:-3.5:-2.0:3.5:2.0"
  "B2A:-3.5:2.0:3.5:-2.0"
  "bottom:-3.5:-2.0:3.5:-2.0"
  "top:3.5:2.0:-3.5:-2.0"
  "corner:-3.5:2.0:3.0:0.0"
)

echo "=== 同场对照实验 ==="
echo "repeats=$REPEATS  policy=$POLICY  outroot=$OUTROOT"

for sc in "${SCENARIOS[@]}"; do
  IFS=':' read -r NAME SX SY GX GY <<< "$sc"
  for rep in $(seq 1 "$REPEATS"); do
    D="$OUTROOT/$DWB_DIR_NAME/${NAME}_r${rep}"
    P="$OUTROOT/ppo/${NAME}_r${rep}"
    if [[ ",$METHODS," == *",dwb,"* ]]; then
      echo ">>> [$NAME r$rep] DWB($DWB_DIR_NAME)  start=($SX,$SY) goal=($GX,$GY)"
      bash gazebo/run_dwb_gazebo.sh "$SX" "$SY" "$GX" "$GY" "$D" "$DWB_DIR_NAME" > "$D.out" 2>&1
      echo "    -> $(cat "$D/${DWB_DIR_NAME}_status.json" 2>/dev/null)"
    fi
    if [[ ",$METHODS," == *",ppo,"* ]]; then
      echo ">>> [$NAME r$rep] PPO  start=($SX,$SY) goal=($GX,$GY)"
      bash gazebo/run_ppo_gazebo.sh "$SX" "$SY" "$GX" "$GY" "$POLICY" "$P" ppo > "$P.out" 2>&1
      echo "    -> $(cat "$P/ppo_status.json" 2>/dev/null)"
    fi
    if [[ ",$METHODS," == *",mppi,"* ]]; then
      M="$OUTROOT/mppi/${NAME}_r${rep}"
      echo ">>> [$NAME r$rep] MPPI  start=($SX,$SY) goal=($GX,$GY)"
      # 复用 DWB 驱动：它只是 NavigateToPose 动作客户端，与具体控制器无关
      NAV2_PARAMS="$MPPI_PARAMS" bash gazebo/run_dwb_gazebo.sh \
          "$SX" "$SY" "$GX" "$GY" "$M" mppi > "$M.out" 2>&1
      echo "    -> $(cat "$M/mppi_status.json" 2>/dev/null)"
    fi
  done
done

echo "=== 全部完成，结果在 $OUTROOT ==="
