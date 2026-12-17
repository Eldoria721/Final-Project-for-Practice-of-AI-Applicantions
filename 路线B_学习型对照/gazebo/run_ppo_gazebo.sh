#!/usr/bin/env bash
# =============================================================================
# 在 Gazebo 里跑一次 PPO 导航（给定起点与目标），录轨迹 + 写状态。
# 用法：
#   bash gazebo/run_ppo_gazebo.sh <start_x> <start_y> <goal_x_map> <goal_y_map> \
#                                 <policy_npz> <outdir> [tag]
# 说明：出生 yaw 固定为 0，故目标点转到 odom 系：goal_odom = goal_map - start
# =============================================================================
set +e
source /opt/ros/humble/setup.bash
source "${ROS_WS:-$HOME/rm_nav_ws}/install/setup.bash"   # ROS 工作空间，默认 ~/rm_nav_ws

SX=$1; SY=$2; GX=$3; GY=$4; POLICY=$5; OUTDIR=$6; TAG=${7:-run}; OBS_SOURCE=${8:-map}
PROJ=$(cd "$(dirname "$(realpath "$0")")/.." && pwd)

# 本机 odom 位姿以世界系为原点（首帧即出生点坐标），故 odom ≈ map，
# 目标点直接用 map 坐标传给节点，无需减出生点。
GX_ODOM=$GX
GY_ODOM=$GY

mkdir -p "$OUTDIR"
LOG="$OUTDIR/${TAG}_sim.log"
CSV="$OUTDIR/${TAG}_traj.csv"
STATUS="$OUTDIR/${TAG}_status.json"
rm -f "$STATUS" "$CSV"

# --- 清理旧的仿真/导航进程（关键：Ignition 的 server 进程名是 `ign gazebo`，不是 gzserver）---
cleanup_all() {
  pkill -9 -f 'ign gazebo' 2>/dev/null
  pkill -9 -f gzserver 2>/dev/null
  pkill -9 -f parameter_bridge 2>/dev/null
  pkill -9 -f rmua19_robot_base 2>/dev/null
  pkill -9 -f 'ros2 launch' 2>/dev/null
  pkill -9 -f ppo_nav_node 2>/dev/null
  pkill -9 -f dwb_driver 2>/dev/null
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

echo "[run_ppo_gazebo] start=($SX,$SY) goal_map=($GX,$GY) goal_odom=($GX_ODOM,$GY_ODOM)"

# --- 启动仿真 ---
ros2 launch "$PROJ/gazebo/sim_field.launch.py" x:=$SX y:=$SY yaw:=0.0 gui:=false \
    > "$LOG" 2>&1 &
LAUNCH_PID=$!

# --- 等待话题就绪（先等 8 s，避免读到上一轮残留话题）---
sleep 8
READY=0
for i in $(seq 1 40); do
  if ros2 topic list 2>/dev/null | grep -q '/red_standard_robot1/robot_base/odom' \
     && ros2 topic list 2>/dev/null | grep -q '/red_standard_robot1/rplidar_a2/scan'; then
    READY=1; break
  fi
  sleep 1
done
echo "[run_ppo_gazebo] topics ready=$READY (waited ${i}s)"
if [ "$READY" != "1" ]; then
  echo "[run_ppo_gazebo] 话题未就绪，退出"; kill $LAUNCH_PID 2>/dev/null
  pkill -f gzserver 2>/dev/null; exit 2
fi
sleep 4   # 让物理稳定

# --- 运行 PPO 节点 ---
python3 "$PROJ/gazebo/ppo_nav_node.py" --ros-args \
  -p policy_file:="$POLICY" -p goal_x:=$GX_ODOM -p goal_y:=$GY_ODOM \
  -p obs_source:=$OBS_SOURCE -p log_csv:="$CSV" -p status_file:="$STATUS" \
  > "$OUTDIR/${TAG}_node.log" 2>&1 &
NODE_PID=$!

# --- 等待结束（最多 80 s）---
for i in $(seq 1 80); do
  [ -f "$STATUS" ] && break
  sleep 1
done

echo "[run_ppo_gazebo] status:"
cat "$STATUS" 2>/dev/null || echo "  (no status file — 可能超时或未结束)"
echo

# --- 清理 ---
kill $NODE_PID 2>/dev/null; kill $LAUNCH_PID 2>/dev/null
cleanup_all
echo "[run_ppo_gazebo] done. outdir=$OUTDIR"
