#!/usr/bin/env zsh
# 兼容旧入口：真正的启动逻辑都在 run_mission.zsh
# （以前这个脚本只是 roslaunch 一层壳，现在统一到 run_mission.zsh）
exec "${0:A:h}/run_mission.zsh" "$@"
