orbit_package 目录说明
======================

python_backup/   最终 Python 版（R=1.5, V=1.8, ACC=2.0, LEAD=0.4，前馈）
  panel.py / detect.py / tmax.sh / mid360_scan.launch / README.txt

cpp_port/        ROS1 C++ 改写版 catkin 包
  README.txt
  orbit_panel/   CMakeLists.txt / package.xml / src / include / launch / scripts

注意
----
1. 主机离线期间打包，未包含主机上的 mid360_scan.yaml；部署时保留主机原 yaml 即可。
2. C++ 版尚未在主机上执行 catkin_make 验证编译。
3. 主机当前仍为 R=1.2 版本，联网后需同步最终 R=1.5 版本。
