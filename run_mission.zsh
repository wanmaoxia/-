#!/usr/bin/env zsh
# =============================================================================
# run_mission.zsh —— 一条命令：环境 → 编译 → 起仿真 → 跑完整任务链
#
# 用法：
#   ./run_mission.zsh                 # 默认：devel 不存在时自动编译，然后起整套
#   ./run_mission.zsh --build         # 强制先 catkin_make
#   ./run_mission.zsh --rviz          # 额外打开 rviz（zzh_pcl.json.rviz，看 /pipeline_* 点云）
#   ./run_mission.zsh --kill          # 先清掉上次残留的 gazebo / px4
#   ./run_mission.zsh --no-avoid      # 只看点云 + 视觉（run_avoidance:=false）
#   ./run_mission.zsh --no-vision     # 不跑视觉（run_vision:=false）
#   ./run_mission.zsh gui:=false ...  # 其余 key:=value 原样传给 roslaunch
#
# 会被拉起的节点：
#   mission.launch（地图 + 随机布置 + PX4 + MAVROS）
#   livox_to_pointcloud2 → world_frame_node → pointcloud_node   （点云链）
#   avoidance_node（起飞 1.2m 悬停 3s → 避障 → 到交换点）
#   ring_node     （找环 → 对准 → 穿过 → 悬停）
#   vision_node + vision_mission（飞二维码 → 解码 → 扫图 → 对准 → 降落）
#
# 第一次在新机器上用，记得先 chmod +x run_mission.zsh
# =============================================================================
emulate -L zsh

SCRIPT_DIR="${0:A:h}"
cd "$SCRIPT_DIR" || { print -u2 "进不去 $SCRIPT_DIR"; exit 1 }

usage() {
  sed -n '3,20p' "${0:A}" | sed 's/^# \{0,1\}//'
}

do_build=0
do_rviz=0
do_kill=0
typeset -a launch_args
launch_args=()

while (( $# )); do
  case "$1" in
    -b|--build)     do_build=1; shift ;;
    --rviz)         do_rviz=1; shift ;;
    -k|--kill)      do_kill=1; shift ;;
    --no-avoid)     launch_args+=(run_avoidance:=false); shift ;;
    --no-vision)    launch_args+=(run_vision:=false); shift ;;
    -h|--help)      usage; exit 0 ;;
    *)              launch_args+=("$1"); shift ;;
  esac
done

print -P "%B%F{cyan}=== 第五关 · 综合任务 ===%f%b"
print    "工作空间：$SCRIPT_DIR"

# ---------------------------------------------------------------- 1) ROS 环境
if [[ -z "${ROS_DISTRO:-}" ]]; then
  if [[ -f /opt/ros/noetic/setup.zsh ]]; then
    print -P "%F{yellow}>>> source /opt/ros/noetic/setup.zsh%f"
    source /opt/ros/noetic/setup.zsh
  else
    print -u2 "找不到 /opt/ros/noetic/setup.zsh —— 你不是在课程的 Ubuntu 20.04 镜像里？"
    exit 1
  fi
fi

# ---------------------------------------------------------------- 2) 清理残留
if (( do_kill )); then
  print -P "%F{yellow}>>> 清理上次残留的 gazebo / px4%f"
  pkill -f gzserver 2>/dev/null
  pkill -f gzclient 2>/dev/null
  pkill -f 'px4'    2>/dev/null
  sleep 1
fi

if pgrep -f 'gzserver|/px4 ' >/dev/null 2>&1; then
  print -P "%F{yellow}>>> 检测到 gazebo/px4 还在运行。如果等下出现端口冲突，先跑 ./run_mission.zsh --kill%f"
fi

# ---------------------------------------------------------------- 3) 编译
if (( do_build )) || [[ ! -f devel/setup.zsh ]]; then
  print -P "%F{yellow}>>> catkin_make%f"
  if ! catkin_make; then
    print -u2 "catkin_make 失败，先解决编译错误"
    exit 1
  fi
fi

source devel/setup.zsh

# ---------------------------------------------------------------- 4) PX4 路径
# 注意顺序：catkin 的 setup.zsh 会重写 ROS_PACKAGE_PATH，所以 PX4 的两行必须放在它后面，
# 否则 roslaunch 会报 Resource not found: px4
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
if [[ -d "$PX4_DIR" ]]; then
  export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH:+$ROS_PACKAGE_PATH:}$PX4_DIR"
  if [[ -d "$PX4_DIR/Tools/sitl_gazebo" ]]; then
    export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PX4_DIR/Tools/sitl_gazebo"
  fi
  if [[ -d "$PX4_DIR/Tools/simulation/gazebo/sitl_gazebo" ]]; then
    export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PX4_DIR/Tools/simulation/gazebo/sitl_gazebo"
  fi
else
  print -P "%F{yellow}>>> 没找到 PX4（$PX4_DIR），roslaunch 可能报 Resource not found: px4%f"
fi

# ---------------------------------------------------------------- 5) 依赖自检
missing=()
for p in airhust_complete_mission i_can_fly simulation livox_ros_driver2; do
  if ! rospack find "$p" >/dev/null 2>&1; then
    missing+=("$p")
  fi
done
if (( ${#missing} > 0 )); then
  print -P "%F{red}>>> 下面这些包找不到：${missing[*]}%f"
  print    "    simulation / livox_ros_driver2 通常装在另一个工作空间（~/airhust_ws），"
  print    "    先把那个工作空间也 source 进来，或参考 _send_to_teammate/README-给队友.md 安装。"
fi

# ---------------------------------------------------------------- 6) 预计日志
cat <<'EOF'
--------------------------------------------------------------
按顺序应该看到这些日志：
  mission_num = 2 (avoidance)      避障开始
  mission_num = 3 (arrived)        到交换点
  RING_HEIGHT_READY / RING_FOUND   穿环开始、找到环
  RING_PASS_DONE                   穿过去了
  >>> 状态 2                       视觉段接管，飞二维码
  二维码解出：doubao / qianwen / pangu
  AUTO.LAND 已下发                 降落
--------------------------------------------------------------
EOF

# ---------------------------------------------------------------- 7) 解锁前置
# 不设的话 PX4 会报 Preflight Fail: No manual control input，
# OFFBOARD 进得去但永远解不了锁，飞机趴着不动。
(
  for i in {1..90}; do
    rostopic list 2>/dev/null | grep -qx '/mavros/state' && break
    sleep 1
  done
  # PX4 刚启动时参数表还没同步完，太早设置会回 "PR: Unknown parameter to set"
  sleep 8
  ok=0
  for t in {1..5}; do
    if rosrun mavros mavparam set COM_RC_IN_MODE 1 >/dev/null 2>&1; then
      ok=1
      break
    fi
    sleep 5
  done
  if (( ok )); then
    print -P "%F{green}>>> 已设置 COM_RC_IN_MODE=1%f"
  else
    print -P "%F{yellow}>>> COM_RC_IN_MODE 没设上（不拦启动，但可能解不了锁）%f"
    print    "    先确认这版 PX4 有没有这个参数： rosrun mavros mavparam get COM_RC_IN_MODE"
    print    "    若报 Unknown parameter：在 roslaunch 的交互终端里敲 param show COM_RC* 或 param show RC* 找真名，"
    print    "    再用 rosrun mavros mavparam set <名字> 1"
  fi
) &

# ---------------------------------------------------------------- 8) 可选 rviz
if (( do_rviz )) && [[ -f zzh_pcl.json.rviz ]]; then
  ( sleep 10; rviz -d "$PWD/zzh_pcl.json.rviz" ) &
fi

# ---------------------------------------------------------------- 9) 起仿真
print -P "%B%F{green}>>> roslaunch i_can_fly world_pointcloud_avoidance.launch ${launch_args[*]}%f%b"
exec roslaunch i_can_fly world_pointcloud_avoidance.launch "${launch_args[@]}"
