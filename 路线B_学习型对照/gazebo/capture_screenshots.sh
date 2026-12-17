#!/usr/bin/env bash
# =============================================================================
# 打开 Gazebo GUI（连接已运行的仿真 server），跑一次 PPO 导航并抓 4 帧截图。
# 用法：bash gazebo/capture_screenshots.sh [start_x start_y goal_x goal_y]
# 产物：results_gazebo/figures/gazebo_gui.png、gazebo_ppo_t{5,10,16,22}s.png
# 依赖：同目录下的 shot.py（按窗口标题抓 Xwayland 窗口）
# =============================================================================
set +e
source /opt/ros/humble/setup.bash
source "${ROS_WS:-$HOME/rm_nav_ws}/install/setup.bash"   # ROS 工作空间，默认 ~/rm_nav_ws

SX=${1:--3.5}; SY=${2:--2.0}; GX=${3:-3.5}; GY=${4:-2.0}
PROJ=$(cd "$(dirname "$(realpath "$0")")/.." && pwd)
OUT="$PROJ/results_gazebo/figures"
SHOT=${SHOT:-$PROJ/gazebo/shot.py}
mkdir -p "$OUT"

cleanup() {
  pkill -9 -f 'ign gazebo'; pkill -9 -f parameter_bridge; pkill -9 -f rmua19_robot_base
  pkill -9 -f ppo_nav_node; pkill -9 -f 'ros2 launch'; sleep 3
}
cleanup

ros2 launch "$PROJ/gazebo/sim_field.launch.py" x:=$SX y:=$SY yaw:=0.0 gui:=false \
    > /tmp/shots_sim.log 2>&1 &
for i in $(seq 1 40); do
  ros2 topic list 2>/dev/null | grep -q '/red_standard_robot1/robot_base/odom' && break
  sleep 1
done
echo "[capture] topics ready after ${i}s"; sleep 4

DISPLAY=:0 timeout 90 ign gazebo -g > /tmp/shots_gui.log 2>&1 &
for i in $(seq 1 25); do
  python3 "$SHOT" --list 2>/dev/null | grep -q Gazebo && break
  sleep 1
done
echo "[capture] GUI window after ${i}s"
python3 "$SHOT" "$OUT/gazebo_gui.png" --window "Gazebo" 2>&1 | tail -1

python3 "$PROJ/gazebo/ppo_nav_node.py" --ros-args \
  -p policy_file:="$PROJ/gazebo/policy_field.npz" \
  -p goal_x:=$GX -p goal_y:=$GY -p obs_source:=map \
  -p log_csv:=/tmp/shots_traj.csv -p status_file:=/tmp/shots_status.json \
  > /tmp/shots_node.log 2>&1 &

prev=0
for t in 5 10 16 22; do
  sleep $((t - prev)); prev=$t
  python3 "$SHOT" "$OUT/gazebo_ppo_t${t}s.png" --window "Gazebo" 2>&1 | tail -1
done

echo "[capture] status:"; cat /tmp/shots_status.json 2>/dev/null; echo
cleanup
echo "[capture] done -> $OUT"
