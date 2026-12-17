#!/usr/bin/env bash
# =============================================================================
# 在 Gazebo 里跑一次 Nav2/DWB 导航（给定起点与目标），采集口径与 PPO 完全一致。
# 用法：
#   bash gazebo/run_dwb_gazebo.sh <start_x> <start_y> <goal_x> <goal_y> <outdir> [tag]
# =============================================================================
set +e
source /opt/ros/humble/setup.bash
source "${ROS_WS:-$HOME/rm_nav_ws}/install/setup.bash"   # ROS 工作空间，默认 ~/rm_nav_ws

SX=$1; SY=$2; GX=$3; GY=$4; OUTDIR=$5; TAG=${6:-dwb}
PROJ=$(cd "$(dirname "$(realpath "$0")")/.." && pwd)
# NAV2_PARAMS：可选的 Nav2 参数文件（用于"全向"等变体对照）；
#   留空则用 rmua19_nav 包内的默认 nav2_params.yaml（差速配置）。
NAV2_PARAMS=${NAV2_PARAMS:-}
mkdir -p "$OUTDIR"
LOG="$OUTDIR/${TAG}_sim.log"
NAVLOG="$OUTDIR/${TAG}_nav.log"
CSV="$OUTDIR/${TAG}_traj.csv"
STATUS="$OUTDIR/${TAG}_status.json"
rm -f "$STATUS" "$CSV"

cleanup_all() {
  pkill -9 -f 'ign gazebo' 2>/dev/null
  pkill -9 -f gzserver 2>/dev/null
  pkill -9 -f parameter_bridge 2>/dev/null
  pkill -9 -f rmua19_robot_base 2>/dev/null
  pkill -9 -f 'ros2 launch' 2>/dev/null
  pkill -9 -f dwb_driver 2>/dev/null
  pkill -9 -f ppo_nav_node 2>/dev/null
  pkill -9 -f controller_server 2>/dev/null
  pkill -9 -f planner_server 2>/dev/null
  pkill -9 -f bt_navigator 2>/dev/null
  pkill -9 -f behavior_server 2>/dev/null
  pkill -9 -f lifecycle_manager 2>/dev/null
  pkill -9 -f nav2_amcl 2>/dev/null
  pkill -9 -f nav2_map_server 2>/dev/null
  pkill -9 -f static_transform_publisher 2>/dev/null
  sleep 3
}

cleanup_all

echo "[run_dwb_gazebo] start=($SX,$SY) goal=($GX,$GY)"
echo "[run_dwb_gazebo] nav2_params=${NAV2_PARAMS:-<rmua19_nav 默认：差速配置>}"

# --- 启动仿真 + Nav2（★ 失败自动重试一次） ---
# 为什么要有重试：`lifecycle_manager` 偶发卡在某个节点的 configure/activate 上
# （实测 2026-10-14：MPPI 批量第 2 次运行时 behavior_server 的 change_state 响应超时，
#  manager 之后再无进展）。这类卡死与控制器无关，但会让该次运行没有 status 文件。
# 同时把"就绪判据"改成查日志字符串 `Managed nodes are active`——
# 原来的 `ros2 lifecycle get` 一旦服务卡住，每个请求都要等满 `timeout 10`，
# 60 次循环最坏要 20 分钟，把一次偶发卡死放大成一次长时间的无效等待。
start_stack() {
  cleanup_all
  echo "[run_dwb_gazebo] 启动仿真 ..."
  rm -f "$LOG" "$NAVLOG"
  ros2 launch "$PROJ/gazebo/sim_field.launch.py" x:=$SX y:=$SY yaw:=0.0 gui:=false \
      > "$LOG" 2>&1 &
  LAUNCH_PID=$!
  sleep 8   # ★先等新仿真真正起来：否则 `ros2 topic list` 可能读到上一轮的残留话题，
            #   导致脚本过早进入下一步（实测会造成 odom 时间戳冻结、driver 永久挂起）
  for i in $(seq 1 40); do
    ros2 topic list 2>/dev/null | grep -q '/red_standard_robot1/robot_base/odom' && break
    sleep 1
  done
  echo "[run_dwb_gazebo] sim topics ready (waited ${i}s)"
  sleep 4

  echo "[run_dwb_gazebo] 启动 Nav2 ..."
  if [ -n "$NAV2_PARAMS" ]; then
    echo "[run_dwb_gazebo] 使用自定义 Nav2 参数：$NAV2_PARAMS"
    ros2 launch rmua19_nav navigation.launch.py rviz:=false params_file:="$NAV2_PARAMS" \
        initial_x:=$SX initial_y:=$SY initial_yaw:=0.0 > "$NAVLOG" 2>&1 &
  else
    ros2 launch rmua19_nav navigation.launch.py rviz:=false \
        initial_x:=$SX initial_y:=$SY initial_yaw:=0.0 > "$NAVLOG" 2>&1 &
  fi
  NAV_PID=$!

  READY=0
  for i in $(seq 1 45); do          # 最多 ~90 s（每 2 s 查一次日志）
    if grep -qa 'Managed nodes are active' "$NAVLOG"; then READY=1; break; fi
    # 兜底：ros2 launch 的输出重定向到文件时是块缓冲，日志字符串可能晚到几十秒，
    # 故每 10 s 用**单次** 5 s 超时的生命周期查询补一次（不再像原来那样双查询 60 轮）。
    if [ $((i % 5)) -eq 0 ]; then
      if timeout 5 ros2 lifecycle get /controller_server 2>/dev/null | grep -q 'active'; then
        READY=1; break
      fi
    fi
    sleep 2
  done
}

start_stack
if [ "$READY" != "1" ]; then
  echo "[run_dwb_gazebo] 第 1 次启动未就绪（lifecycle_manager 未到 active），清理后重试一次"
  kill $NAV_PID $LAUNCH_PID 2>/dev/null
  start_stack
fi
echo "[run_dwb_gazebo] nav2 active=$READY"
if [ "$READY" != "1" ]; then
  echo "[run_dwb_gazebo] Nav2 未就绪（重试后仍失败），退出"
  kill $NAV_PID $LAUNCH_PID 2>/dev/null; cleanup_all; exit 2
fi
# 等地图发布 + AMCL 收敛
timeout 10 ros2 topic echo --once /map > /dev/null 2>&1
sleep 8

# --- 驱动 ---
python3 "$PROJ/gazebo/dwb_driver.py" --ros-args \
  -p goal_x:=$GX -p goal_y:=$GY -p log_csv:="$CSV" -p status_file:="$STATUS" \
  > "$OUTDIR/${TAG}_driver.log" 2>&1 &
DRV_PID=$!

for i in $(seq 1 120); do
  [ -f "$STATUS" ] && break
  sleep 1
done
echo "[run_dwb_gazebo] status:"
cat "$STATUS" 2>/dev/null || echo "  (no status file)"
echo

kill $DRV_PID 2>/dev/null; kill $NAV_PID 2>/dev/null; kill $LAUNCH_PID 2>/dev/null
cleanup_all
echo "[run_dwb_gazebo] done. outdir=$OUTDIR"
