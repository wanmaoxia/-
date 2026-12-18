#!/bin/bash
set -eu
cd "$(dirname "$0")"
case "${1:-}" in
  hardware) exec roslaunch fly_demo utils.launch ;;
  radar)
    until rosnode list >/dev/null 2>&1; do sleep 1; done
    exec roslaunch "$PWD/mid360_scan.launch" ;;
  panel)
    until rosnode list >/dev/null 2>&1; do sleep 1; done
    exec python3 -u panel.py "${2:-check}" ;;
esac
for cmd in tmux rospack roslaunch rosnode python3; do command -v "$cmd" >/dev/null || exit 1; done
session=orbit_real
if tmux -L pillar_real has-session -t "$session" 2>/dev/null; then
  echo "检测到 orbit_real，连接原会话（不修改模式）"
  exec tmux -L pillar_real attach -t "$session"
fi
mode=${1:-check}
[[ "$mode" == check || "$mode" == flight ]] || exit 2
[[ "${ROS_MASTER_URI:-http://localhost:11311}" =~ ^http://(localhost|127\.0\.0\.1):11311/?$ ]] || { echo "Local ROS master only"; exit 1; }
[[ -c /dev/ttyACM0 ]] || { echo "Missing ttyACM0"; exit 1; }
for pkg in fly_demo pointcloud_to_laserscan mavros fast_lio livox_ros_driver2 mid360_px4; do rospack find "$pkg" >/dev/null; done
python3 -c 'import panel'
if rosnode list >/dev/null 2>&1 || pgrep -x mavros_node >/dev/null; then
 echo "已有 ROS 或 MAVROS 运行，拒绝重复启动"; exit 1
fi
tmux -L pillar_real new-session -d -s "$session" -n orbit -x 155 -y 44 -c "$PWD" 'bash tmax.sh hardware'
tmux -L pillar_real set-window-option -t "$session:orbit" remain-on-exit on
tmux -L pillar_real split-window -v -t "$session:orbit" -c "$PWD" 'bash tmax.sh radar'
tmux -L pillar_real split-window -h -f -t "$session:orbit" -c "$PWD" "bash tmax.sh panel $mode"
exec tmux -L pillar_real attach -t "$session"
