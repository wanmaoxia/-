C++ 改写版 orbit_panel
=======================

这是 orbit_real_panel Python 脚本（panel.py + detect.py）的 ROS1 C++ 重写版本。
业务逻辑与最后一版 Python 一致：
- 绕柱中心半径 R=1.5 m，高度 H=0.8 m，圈数 LAPS=20
- 速度 V=1.8 m/s，加速度斜率 ACC=2.0，相位超前 LEAD=0.4
- 切向速度前馈 + 向心加速度前馈
- 状态机 GROUND -> STREAM -> ASCEND -> ORBIT -> SETTLE -> LAND，带 HOVER/HOLD
- 雷达点云到水平面投影、0.6m 方形柱面拟合（detect.cpp）
- 自动解锁（/mavros/cmd/arming）与重试、AUTO.LAND（/mavros/set_mode）
- panel.log 持久日志写入当前工作目录

目录结构
--------
orbit_panel/
  CMakeLists.txt
  package.xml
  include/orbit_panel/detect.hpp
  src/detect.cpp
  src/orbit_panel.cpp
  launch/mid360_scan.launch
  scripts/tmax_cpp.sh

编译方法
--------
mkdir -p ~/orbit_cpp_ws/src
cp -r orbit_panel ~/orbit_cpp_ws/src/
cd ~/orbit_cpp_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash

运行方法
--------
把 scripts/tmax_cpp.sh 和 launch/mid360_scan.launch 放到原来的 orbit_one 目录
（保留已有的 mid360_scan.yaml 和 utils.launch 依赖），确保当前终端已 source
~/orbit_cpp_ws/devel/setup.bash，然后：

  cd ~/Desktop/orbit_one
  bash tmax_cpp.sh flight     # 或 check

也可以单独运行面板（需要 ROS master、mavros、雷达节点已启动）：

  rosrun orbit_panel orbit_panel flight

日志：当前目录下 panel.log

说明
----
- 原 Python 的 tmax.sh/launch/yaml 属于启动与配置，不涉及业务逻辑，C++ 版继续沿用；
  本包内附带 mid360_scan.launch 与 tmax_cpp.sh 供替换参考。
- 编译需要 ROS Noetic 的 roscpp、mavros_msgs、sensor_msgs、nav_msgs、
  geometry_msgs、message_filters 和 Eigen3。
- 由于主机当时离线，未包含远程的 mid360_scan.yaml 和额外 Python 工具文件。
