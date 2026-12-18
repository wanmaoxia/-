Python 版绕飞程序备份（最终参数版）
==================================

文件说明
--------
panel.py             主控脚本（原 orbit_real_panel_min.py / 远程 panel.py）
detect.py            雷达 0.6m 方形柱面检测
tmax.sh              三窗格 tmux 启动脚本（hardware / radar / panel）
mid360_scan.launch   Mid360 点云转 LaserScan 的 launch

当前参数
--------
R=1.5  H=0.8  LAPS=20  V=1.8  ACC=2.0  LEAD=0.4
切向速度前馈 + 向心加速度前馈

状态机
------
GROUND -> STREAM -> ASCEND -> ORBIT -> SETTLE -> LAND
异常或按键 0 -> HOLD（悬停接管）；无柱心 -> HOVER

部署
----
以上文件放入无人机主机 ~/Desktop/orbit_one/ 目录（覆盖前先备份）。
注意：mid360_scan.launch 引用了同目录的 mid360_scan.yaml，
本压缩包未包含 yaml（导出时主机离线，未能读取），部署时保留主机上原有 yaml 即可。

运行
----
cd ~/Desktop/orbit_one
bash tmax.sh flight    # 或 check
日志写入同目录 panel.log
