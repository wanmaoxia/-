[README.md](https://github.com/user-attachments/files/35928385/README.md)
# 第五关 · 综合任务（airhust 2026 梯队任务）

> 四人小组完成的第五关：**避障 → 穿环 → 视觉识别 → 降落到指定图片**。
> 本仓库包含完整工作空间、各模块文档与一键启动脚本。

```
./run_mission.zsh          # 环境 → 编译 → 仿真 → 完整任务链
```

---

## 一、任务链路

```
起飞 1.2 m
   ↓
避障（人工势场，穿过随机柱子区）
   ↓  到交换点 (6.0, 0.0) 悬停
穿环（点云检测方框 → 对准 → 穿过 → 前飞 1.5 m）
   ↓  悬停等视觉
视觉（飞二维码 → 解码 → 扫三张图 → 认出对应那张 → 对准 → 降落）
   ↓
AUTO.LAND
```

任务书里的随机性，本仓库全部覆盖：

| 随机项 | 处理方式 |
|---|---|
| 柱子摆放（25 种布局） | 避障用实时点云，不依赖先验地图 |
| 门的位置（一固定一随机） | 同上 |
| 环的位置 | 点云实时检测（`ring_detect.h`） |
| 二维码内容（三选一） | `cv2.QRCodeDetector` 实时解码 |
| 三张图片的位置 | 逐点扫描 + ORB 特征识别 |

---

## 二、系统架构

三个飞行节点串联，**任何时刻只有一个节点在往 `/mavros/setpoint_raw/local` 发指令**：

```
avoidance_node ──/mission/avoidance_done──▶ ring_node ──/mission/ring_done──▶ vision_mission
               ◀──────/mission/handover─────           ◀──/mission/vision_takeover──
```

| 信号 | 谁发 | 谁收 | 作用 |
|---|---|---|---|
| `/mission/avoidance_done` | 避障 | 穿环 | 到交换点了，可以接手 |
| `/mission/handover` | 穿环 | 避障 | 我要飞了，你停发并退出 |
| `/mission/ring_done` | 穿环 | 视觉 | 穿完了，可以接手 |
| `/mission/vision_takeover` | 视觉 | 穿环 | 我已接管，你停发并退出 |

**为什么要这么设计**：PX4 的 OFFBOARD 只认最后一条设定点，两个节点同时发会让飞机抖动甚至失控。
每个环节「上一步发信号 → 下一步接管 → 接管方回一个『我已接管』让上一步停手」，
保证控制权是**显式交接**的，不靠时间猜。

感知侧链路：

```
Livox 点云 → livox_to_pointcloud2 → world_frame_node（转 odom 系）
                                        ↓ /livox/points_world
                                   pointcloud_node（直通滤波）
                                        ↓ /pipeline_denoised
                                   avoidance_node

下视相机 → /usb_cam/image_raw → vision_node（QR + ORB 识别）
                                        ↓ /vision/*
                                   vision_mission（飞行 + 降落）
```

---

## 三、目录结构

```
5关/
├── run_mission.zsh                     # 一键启动（环境/编译/仿真/全链）
├── run_world_avoidance.zsh             # 旧入口，内部转调 run_mission.zsh
├── zzh_pcl.json.rviz                   # 点云调试配置（--rviz 时加载）
└── src/
    ├── airhust_complete_mission/       # 官方关卡包（地图、随机布置、靶标模型）
    │   ├── launch/mission.launch
    │   ├── scripts/spawn_random.py      # 随机柱子/门/环/二维码/图片位置
    │   ├── scripts/pillar_layouts.json  # 25 种柱子布局
    │   ├── models/{qr_*,pad_*,h_pad}/   # 二维码、三张图片、起飞点
    │   └── worlds/mission.world
    └── i_can_fly/                       # 我们自己的包
        ├── include/
        │   ├── ring_detect.h            # 穿环检测（header-only，PCL）
        │   ├── ring_pass.hpp            # 穿环动作（找环→对准→穿越→交接）
        │   ├── avoidance.h              # 人工势场
        │   └── template.h               # 起飞/巡航等模板
        ├── src/
        │   ├── avoidance.cpp            # 避障 + 状态机
        │   ├── ring_node.cpp            # 穿环节点（参数化封装）
        │   ├── pcl_node.cpp             # 点云直通滤波
        │   ├── world_frame.cpp          # 机体系 → odom 系
        │   └── change_pcl.cpp           # Livox CustomMsg → PointCloud2
        ├── scripts/
        │   ├── vision_node.py           # 二维码解码 + ORB 识别 + 定位
        │   └── vision_mission_node.py   # 视觉段状态机 + 飞行 + 降落
        ├── launch/
        │   ├── world_pointcloud_avoidance.launch   # 主 launch
        │   ├── avoidance.launch
        │   ├── vision.launch
        │   └── vision_mission.launch    # 含 /mission/handover 的 remap
        ├── config/avoidance.yaml
        └── docs/                        # 各模块详细文档（见文末索引）
```

---

## 四、快速开始

### 1. 依赖

```bash
# ROS 侧
sudo apt install -y ros-noetic-cv-bridge python3-rospkg

# 视觉必须用 pip 装的 opencv（系统自带 4.2 的二维码只能定位、不能解码）
pip3 install --user 'opencv-contrib-python<4.11' 'numpy<2'
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2.QRCodeDetector(),'detectAndDecodeMulti'))"
# 期望：4.x True
```

> Ubuntu 20.04 是 Python 3.8，**必须卡住 `numpy<2`**，否则 opencv 起不来。
> 系统 OpenCV 4.2 缺 QUIRC，运行时打印
> `Library QUIRC is not linked. No decoding is performed.`——这就是必须换 pip 版的原因。

`simulation` 和 `livox_ros_driver2` 通常在另一个工作空间（`~/airhust_ws`），需要先 `source` 进来。

### 2. 编译与运行

```bash
chmod +x run_mission.zsh
./run_mission.zsh --kill      # 第一次建议先清残留
```

常用开关：

| 开关 | 作用 |
|---|---|
| `--build` | 强制先 `catkin_make` |
| `--kill` | 清掉上次残留的 gazebo / px4 |
| `--rviz` | 加载 `zzh_pcl.json.rviz` 看点云 |
| `--no-avoid` | 只跑点云 + 视觉 |
| `--no-vision` | 不跑视觉 |
| `gui:=false` | 其余 `key:=value` 原样传给 roslaunch |

脚本会自动做四件事：source ROS、必要时编译、补 PX4 的 `ROS_PACKAGE_PATH`（必须在 catkin 之后）、
后台设置 `COM_RC_IN_MODE=1`。

> **注意**：部分 PX4 版本没有 `COM_RC_IN_MODE` 参数，会打印
> `PR: Unknown parameter to set`，**不影响运行**（SITL 下用 OFFBOARD 仍能解锁）。

### 3. 正常应该看到的日志顺序

```
mission_num = 2 (avoidance)      避障开始
mission_num = 3 (arrived)        到交换点
RING_HEIGHT_READY / RING_FOUND   穿环开始、找到环
RING_PASS_DONE                   穿过去了
>>> 状态 2                       视觉段接管，飞二维码
二维码解出：doubao / qianwen / pangu
已降到相对高度 0.xx m，切 AUTO.LAND
AUTO.LAND 生效中，armed=False     落地并上锁
```

---

## 五、各模块说明

### 1. 点云链

`world_frame_node` 把机体系点云转到 **odom 系（原点 = 起飞点）**，
`pointcloud_node` 做直通滤波输出 `/pipeline_denoised` 给避障用。

> **本机环境提示**：如果没装 `livox_ros_driver2`，`livox_to_pointcloud2` 编译不出来，
> 点云链就没有数据、避障无法起飞。仓库提供了一份 **`CMakeLists_livox可选.txt`**，
> 把 livox 改成可选，这样其余节点（含穿环节点和视觉）都能正常编译。
> 代价是点云链不可用——**视觉段完全不受影响，可以独立验证**。

### 2. 避障（`avoidance.cpp` + `avoidance.h`）

人工势场法，目标点由 `config/avoidance.yaml` 给（`target_x: 6.0 / target_y: 0.0`）。

**踩过的坑**：同一个节点里混了两套高度语义——起飞段用相对高度、巡航段用绝对高度。
odom 的 z 零点不在水平面上（实测每次启动可能是 −0.05 / 1.01 / 1.71），
绝对高度会把飞机送上错误高度，其中一次表现是「避障很顺，其实是从柱顶上飞过去」。

**修法**：巡航段也改成相对高度 `init_position_z_take_off + g_altitude`。

### 3. 穿环（`ring_detect.h` + `ring_pass.hpp` + `ring_node.cpp`）

检测三步过滤：

| 步骤 | 做法 | 目的 |
|---|---|---|
| ① 高度切片 | `\|z − z_center\| < z_half`（**相对飞机的高度**） | 只取与飞机同高的一层 |
| ② 薄层筛选 | 以 x 中位数为环平面，`\|x − x_med\| < 0.3` | 滤掉前后无关点 |
| ③ 横向连通段 | y 按 5 cm 分格取最长连续段 | 滤掉同平面但横向很远的墙 |

防误判：中心空洞检验（环心区域点数占比 > 25% 判无效）+ 厚度阈值 + 宽高比。
检测前先把点云转进**机头坐标系**，厚度阈值随 `|yaw|` 放宽。

穿越规约：保持 1.2 m 安全距离对准 → `|dy| < 0.30` 才允许前进 → 穿过后多飞 1.5 m → 悬停等视觉。
偏差 8 秒不收敛就主动放弃并返回 `true`，让后续流程继续。

**实测精度**：

| 项 | 检测值 | 真值 | 误差 |
|---|---:|---:|---:|
| 环心 x | 1.91 | 2.01 | 0.10 m |
| 环心 y | −0.11 | −0.02 | 0.09 m |
| 环心 z | 1.29 | 1.17 | 0.12 m |
| 宽度 | 1.15 | 1.15 | 0.00 m |

加横向直方图连通段后，中心误差从 **0.302 m 降到 0.023 m**。

### 4. 视觉（`vision_node.py` + `vision_mission_node.py`）

识别节点（10 Hz）：

| 能力 | 方法 |
|---|---|
| 二维码解码 | `cv2.QRCodeDetector`，**连续 3 帧一致**才确认 |
| 三张图片识别 | **ORB 特征点 + RANSAC 单应** |
| 图片中心定位 | 单应变换把模板中心投到画面 → 归一化偏差 |
| 地面坐标 | 按高度和视场角反投影，再按 yaw 旋到 odom 系 |

任务节点状态机：

```
S0 等交接（/mission/handover 或 /mission/ring_done，双话题订阅）
S1 无缝保持 1 秒（沿用上一步的掩码，避免 PX4 failsafe）
S2 飞到二维码 (13.0, 0.0, 1.2)
S3 悬停解码（15 s 失败 → 降到 1.0 m 重试一次）
S4 扫描三张图 (15,2) → (15,0) → (15,−2)
S5 视觉伺服对准（收敛到 ±0.03）
S6 缓降 0.15 m/s 到相对高度 ≤0.35 m，**8 秒兜底强制降落**
S7 AUTO.LAND，落地后**不再发设定点**
```

**为什么用 ORB 而不是模板匹配**：

| 目标 | 模板匹配最高分 | ORB 内点数 |
|---|---:|---:|
| doubao | 0.52 | **400** |
| qianwen | 0.51 | **34** |
| pangu | — | **106** |

模板匹配的两个分数挨着，分不开；原因是 Gazebo 渲染把贴图压暗（画面最亮只有 137/255），
而且相机贴太近时只看到 pad 的一部分，整块匹配必然失效。

**ORB 调参**：默认 `fastThreshold=20` 会把「纹理平」的贴图几乎全过滤掉——

| 贴图 | 默认 | `fastThreshold=5` |
|---|---:|---:|
| doubao | 656 点 | 2758 点 |
| qianwen | 266 点 | 407 点 |
| **pangu** | **53 点** | **1125 点** |

最终参数：`nfeatures=3000, fastThreshold=5, edgeThreshold=15, 模板 512×512`。

---

## 六、坐标约定（最容易错的地方）

`world_frame_node` 输出的是 **odom 系，原点 = 起飞点**，不是地图绝对坐标：

```
odom = world + (9.5, 4.0) = 任务书坐标 + (−0.5, +4.0)
```

| 目标 | odom 坐标 |
|---|---|
| 环 | x ∈ [8.5, 11.0]，y ∈ [−1.3, 0.3]，z ≈ 1.2 |
| 二维码 | **(13.0, 0.0)** |
| 三张图片 | **(15.0, 2.0) / (15.0, 0.0) / (15.0, −2.0)** |

**修改出生点时必须同步改坐标**。`vision_mission.launch` 已经把坐标参数化：

```bash
# 从默认 H 点起飞（比赛时的正常情况）
roslaunch i_can_fly vision_mission.launch

# 从 world (3.0, −4) 起飞测试（跳过障碍直接测视觉段）
roslaunch i_can_fly vision_mission.launch qr_x:=0.5 pad_x:=2.5
```

高度同理：视觉段所有高度命令都走 `z_offset + 相对高度`，
`z_offset` 取节点启动时首帧 odom 的 z。

---

## 七、实测结果

### 视觉段完整闭环（仿真）

```
[INFO] >>> 状态 1 （无缝保持 1 秒）
[INFO] >>> 状态 2 → 飞向二维码 (0.5, 0.0)
[INFO] >>> 状态 3 （已到二维码上方）
[INFO] 二维码解出：doubao
[INFO] 在 (2.5, 2.0) 认出 doubao
[INFO] 对准完成（-0.028, -0.013），开始降落       ← 偏差 2.8%，约 3 cm
[INFO] >>> 状态 6 （缓降）
[INFO] 已降到相对高度 0.xx m，切 AUTO.LAND
[INFO] AUTO.LAND 已下发（mode_sent=True）
[INFO] AUTO.LAND 生效中，armed=False              ← 落地并上锁
```

旁观飞控状态：

```
[旁观] mode=OFFBOARD  armed=True  z=1.35
[旁观] mode=OFFBOARD  armed=True  z=1.28       ← 下降
[旁观] mode=AUTO.LAND armed=True  z=0.00       ← AUTO.LAND 生效
[旁观] mode=AUTO.LAND armed=True  z=-0.05
[旁观] mode=AUTO.LAND armed=False z=-0.05      ← 上锁
```

> z 变负是 PX4 落地瞬间 EKF 高度估计漂移，**`armed=False` 才是真落地的判据**。

### 识别侧

| 项 | 结果 |
|---|---|
| 二维码 | `harrypjh` / `dunantedage1` / `doubao` / `qianwen` / `pangu` |
| 三张图片 ORB 内点 | 400 / 34 / 106（第二名都是 0） |
| 识别频率 | 10 Hz，单帧 ORB 约 30–50 ms |

---

## 八、已知问题与修复

### 已修

| # | 问题 | 修法 |
|---|---|---|
| 1 | 节点一启动就退出 | `avoidance.cpp` 开头有 `std::cin >> choice`，被 launch 拉起时读到 EOF 直接 return；补 `confirm_start:=false` |
| 2 | 避障高度基准混用 | 巡航段改相对高度 `init_position_z_take_off + g_altitude` |
| 3 | 视觉段全用绝对高度 | 加 `z_offset`，所有高度走 `z_offset + 相对值` |
| 4 | 主 launch 一条空转 remap | 删除 `/cloud_registered → /livox/points_world` |
| 5 | 把地面/墙当环 | 高度窗口改「相对飞机」+ 中心空洞检验 + 厚度阈值 |
| 6 | 40 秒找不到环 | 穿环段开头主动飞到 `起飞点 + 1.2 m` |
| 7 | 宽度算错轴 | 宽用 y 跨度、高用 z 跨度、厚用 x 跨度 |
| 8 | 横向墙污染环心 | y 方向 5 cm 直方图连通段，误差 0.302 → 0.023 m |
| 9 | 偏航时薄层切歪 | 点云先转进机头系，厚度阈值随 `\|yaw\|` 放宽 |
| 10 | 发现环时已贴上框 | 对准保持 1.2 m 安全距离，太近先后退 |
| 11 | 从环边硬挤 | `\|dy\| < 0.30` 才允许前进 |
| 12 | 偏差不收敛卡死 | 停车 8 s 主动放弃，`return true` 继续任务 |
| 13 | 视觉节点自我触发交接 | `/rosout` 兜底排除自身来源，要求日志以关键字开头且 3 秒内 |
| 14 | 明明识别对却判「不是目标」 | `pad_seen` 只在名字变化时发布，改用 `pad_offset` 判活 |
| 15 | 换出生点后飞错方向 | 视觉坐标参数化（`qr_x/pad_x`） |
| 16 | **视觉最后不落地** | 落地判据从「绝对高度」改成「**相对高度 + 8 秒兜底**」；超时改**墙钟**；落地后**停发设定点** |
| 17 | **交接信号收不到，卡在状态 0** | launch 里的 remap 没生效；改成**源码双话题订阅** `/mission/handover` + `/mission/ring_done` |

### 仍存在（属设计取舍，答辩可讲）

| # | 项 | 现状 | 若要改 |
|---|---|---|---|
| 1 | 穿环高度无闭环 | `position.z = ring.z` 单点设定，实测漂 ±0.15 m | 加高度 P 控制（环洞半高 0.375 m，够用） |
| 2 | 视觉降落最后 1 m 开环 | 相机贴太近看不到 pad，纯下降 | 用激光测高或降到更低再伺服 |
| 3 | 三张图固定顺序扫描 | 最坏要飞三个点 | 用 `/vision/pad_target` 做全局定位 |
| 4 | 环只能找正前方 ±2 m | 检测窗口固定 | 按机头朝向扩成扇区 |
| 5 | 门框可能误判成环 | 尺寸都接近 1×1 m | 加「四条边」判据 |

---

## 九、分工

| 角色 | 交付内容 |
|---|---|
| 避障 A | 人工势场、状态机、`avoidance.cpp` |
| 避障 B | 点云链（`world_frame` / `pcl_node`）、建图与调试 |
| 点云 / 穿环 | `ring_detect.h`、`ring_pass.hpp`、`ring_node.cpp` 与精度调优 |
| 视觉 | `vision_node.py`（QR + ORB 识别）、`vision_mission_node.py`（视觉段飞行与降落） |

集成部分（三节点交接、`run_mission.zsh`、文档汇总、问题修复）由全组共同完成。

---

## 十、文档索引

| 文档 | 内容 |
|---|---|
| `src/i_can_fly/docs/穿环模块说明.md` | 穿环算法、参数、精度、日志关键字 |
| `src/i_can_fly/docs/穿环节点说明.md` | ring_node 的话题、时序、参数 |
| `src/i_can_fly/docs/视觉段交付说明.md` | 视觉节点接口、状态机、ORB 原理与实测 |
| `src/i_can_fly/docs/视觉段接入说明.md` | 视觉段在本工程里的改动记录 |
| `src/i_can_fly/docs/已知问题与修复.md` | 逐条问题链与修法 |
| `CMakeLists_livox可选.txt` | 没装 `livox_ros_driver2` 时的编译方案 |

---

## 十一、答辩要讲的三件事

1. **交接靠显式信号，不靠时间猜**——四个 latch 话题，任何时刻只有一个节点在发设定点。
2. **默认参数不是万能钥匙**——`fastThreshold=20` 让 pangu 只剩 53 个特征点，
   不单独跑一遍这个目标永远发现不了它静默失败。
3. **落地判据不能依赖绝对高度、兜底逻辑不能用仿真时间**——
   这两条都是实测踩出来的：飞机贴着图片悬停 16 秒不落，
   查出来是 odom 的 z 基准不可信 + `TM : Time jump detected` 让超时失效。
