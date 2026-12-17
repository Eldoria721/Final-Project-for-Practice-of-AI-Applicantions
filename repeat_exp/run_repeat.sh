#!/usr/bin/env bash
# RMUA19 A->B 重复性实验（N 次），每轮重启仿真+导航，汇总成功率/误差/时间。
# 用法: bash run_repeat.sh [N]   （N 默认 10）
set -u

N=${1:-10}
WS=${WS:-$HOME/rm_nav_ws}
GOAL_X=3.5
GOAL_Y=2.0
OUTDIR=repeat_results
mkdir -p "$OUTDIR"

set +u   # ROS 2 Humble 的 setup.bash/local_setup.sh 引用了未定义变量（AMENT_TRACE_SETUP_FILES 等），set -u 下会致命退出
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u   # 恢复 nounset

echo "==> 工作空间: $WS  实验次数: $N"

wait_nav2() {
  for i in $(seq 1 90); do
    local ready=1
    for n in amcl controller_server planner_server behavior_server bt_navigator map_server; do
      if ! timeout 5 ros2 lifecycle get /$n 2>/dev/null | grep -q "active \[3\]"; then ready=0; break; fi
    done
    if [ $ready -eq 1 ]; then return 0; fi
    sleep 1
  done
  echo "!! Nav2 未在 90s 内就绪"; return 1
}

wait_sim() {
  for i in $(seq 1 60); do
    if ign model --list 2>/dev/null | grep -q "red_standard_robot1"; then return 0; fi
    sleep 1
  done
  echo "!! 机器人在 60s 内未出现"; return 1
}

SUMMARY="$OUTDIR/summary.csv"
echo "run,success,odom_final_error_m,amcl_final_error_m,reach_015m_s,odom_path_len_m" > "$SUMMARY"

for run in $(seq 1 "$N"); do
  echo ""
  echo "================ 第 $run/$N 次 ================"

  # 0) 清场，确保上一轮进程已停
  pkill -f "ros2 launch rmua19_nav" 2>/dev/null
  pkill -f "ign gazebo" 2>/dev/null
  pkill -f "ros_gz_sim" 2>/dev/null
  pkill -f "ros_gz_bridge/parameter_bridge" 2>/dev/null
  pkill -f "/opt/ros/humble/lib/nav2_" 2>/dev/null
  pkill -f "static_transform_publisher" 2>/dev/null   # launch 偶发未回收的子进程，残留会重复发布 TF
  pkill -f "rmua19_robot_base" 2>/dev/null            # 同上，残留会重复发布 odom/TF 污染测量
  sleep 2

  # 1) 启动仿真（headless）
  echo "-- 启动仿真"
  ros2 launch rmua19_nav sim.launch.py > "$OUTDIR/sim_$run.log" 2>&1 &
  SIM_PID=$!
  wait_sim || { echo "!! 本轮跳过"; continue; }
  sleep 2

  # 2) 启动导航栈
  echo "-- 启动导航栈"
  ros2 launch rmua19_nav navigation.launch.py rviz:=false > "$OUTDIR/nav_$run.log" 2>&1 &
  NAV_PID=$!
  wait_nav2 || { echo "!! 本轮跳过"; continue; }

  # 3) 记录轨迹（180s 自动停，供后处理算指标）
  echo "-- 记录轨迹"
  python3 "$WS/src/rmua19_nav/tools/record_trajectory.py" \
      --out "$OUTDIR/traj_$run.csv" --duration 180 > "$OUTDIR/rec_$run.log" 2>&1 &
  REC_PID=$!

  # 4) 发目标（阻塞到结果；180s 超时兜底）
  echo "-- 发送目标 B ($GOAL_X, $GOAL_Y)"
  timeout 180 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $GOAL_X, y: $GOAL_Y}, orientation: {w: 1.0}}}}" \
    > "$OUTDIR/goal_$run.log" 2>&1
  if grep -q "SUCCEEDED" "$OUTDIR/goal_$run.log"; then SUCCESS=1; else SUCCESS=0; fi

  # 5) 停轨迹记录并算指标
  kill -INT $REC_PID 2>/dev/null
  sleep 1
  METRICS=$(python3 "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/metrics_from_traj.py" \
      --csv "$OUTDIR/traj_$run.csv" --goal $GOAL_X $GOAL_Y --run $run --success $SUCCESS)
  echo "   结果: $METRICS"
  echo "$METRICS" > "$OUTDIR/metrics_$run.json"

  # 6) 停止本轮进程
  kill $NAV_PID 2>/dev/null; kill $SIM_PID 2>/dev/null
  sleep 2
  pkill -f "ros2 launch rmua19_nav" 2>/dev/null
  pkill -f "ign gazebo" 2>/dev/null
  pkill -f "ros_gz_sim" 2>/dev/null
  pkill -f "ros_gz_bridge/parameter_bridge" 2>/dev/null
  pkill -f "/opt/ros/humble/lib/nav2_" 2>/dev/null
  sleep 2

  # 7) 写汇总行
  EF=$(echo "$METRICS" | python3 -c "import sys,json;print(json.load(sys.stdin).get('odom_final_error_m') or '')")
  AF=$(echo "$METRICS" | python3 -c "import sys,json;print(json.load(sys.stdin).get('amcl_final_error_m') or '')")
  RT=$(echo "$METRICS" | python3 -c "import sys,json;print(json.load(sys.stdin).get('reach_015m_s') or '')")
  PL=$(echo "$METRICS" | python3 -c "import sys,json;print(json.load(sys.stdin).get('odom_path_len_m') or '')")
  echo "$run,$SUCCESS,$EF,$AF,$RT,$PL" >> "$SUMMARY"
done

echo ""
echo "================ 汇总 ================"
python3 - "$SUMMARY" <<'PYEOF'
import sys, csv
rows = list(csv.DictReader(open(sys.argv[1])))
n = len(rows)
succ = [r for r in rows if r['success'] == '1']
print("总实验次数: %d" % n)
if n:
    print("成功次数: %d  成功率: %.1f%%" % (len(succ), len(succ)/n*100))
def stat(rs, key):
    vals = [float(r[key]) for r in rs if r[key] not in ('', 'None', 'nan')]
    if not vals: return "N/A"
    m = sum(vals)/len(vals)
    sd = (sum((v-m)**2 for v in vals)/len(vals))**0.5
    return "mean=%.3f  std=%.3f  n=%d" % (m, sd, len(vals))
print("终点误差(odom, 成功例): " + stat(succ, 'odom_final_error_m'))
print("到达时间(成功例, s):    " + stat(succ, 'reach_015m_s'))
print("路径长度(成功例, m):    " + stat(succ, 'odom_path_len_m'))
PYEOF
echo "结果目录: $OUTDIR/"
