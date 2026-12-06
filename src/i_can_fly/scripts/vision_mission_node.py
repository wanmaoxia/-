#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vision_mission_node.py —— 第五关 视觉段任务节点（从交接点一直做到降落）

流程：
    S0 等交接      /mission/handover（Bool，优先）或 /rosout 里的 HANDOVER_TO_VISION
    S1 无缝保持    1 秒，沿用她交接时的 mask 与高度，避免 PX4 failsafe
    S2 飞去二维码  (13.0, 0.0, 1.2)
    S3 悬停解码    等 /vision/qr_result；15 秒没结果就降到 1.0 m 重试一次
    S4 扫描图片    依次飞 (15,2) (15,0) (15,-2)，认出与二维码同名的那张
    S5 对准        用 /vision/pad_offset 做视觉伺服
    S6 降落        0.15 m/s 缓降到 0.25 m，再切 AUTO.LAND
    S7 完成 / 中止

坐标：local ENU（odom），起飞点为原点。
"""

import math
import time

import rospy
from geometry_msgs.msg import Point
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import SetMode, SetModeRequest
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from std_msgs.msg import Bool, String

# ---------------- 坐标（相对出生点，可在 launch 里覆盖）----------------
# 注意：odom 原点是"出生点"，不是地图绝对位置。
#   从标准 H 点（world −9.5, −4）起飞时：二维码 (13.0, 0)、图片 (15, ±2)
#   从别处起飞时（测试用），坐标要跟着改，例如出生在 world (3.0, −4) 时：
#       roslaunch i_can_fly vision_mission.launch qr_x:=0.5 pad_x:=2.5
QR_POINT = (13.0, 0.0)
PAD_POINTS = [(15.0, 2.0), (15.0, 0.0), (15.0, -2.0)]


def load_coords():
    """从私有参数读坐标，默认值 = 标准出生点的值"""
    qx = rospy.get_param("~qr_x", 13.0)
    qy = rospy.get_param("~qr_y", 0.0)
    px = rospy.get_param("~pad_x", 15.0)
    ys = rospy.get_param("~pad_ys", [2.0, 0.0, -2.0])
    return (qx, qy), [(px, float(y)) for y in ys]

CRUISE_ALT = 1.4          # 交接高度（和她的 ALTITUDE 一致）
DECODE_ALT = 1.2          # 二维码上方解码高度
DECODE_ALT_RETRY = 1.0    # 第一次解不出时降到这个高度
SCAN_ALT = 1.2            # 扫描 pad 高度
ALIGN_ALT = 1.0           # 视觉伺服高度
LAND_FLOOR = 0.25         # 降到这个高度就交给 AUTO.LAND

TOL_XY = 0.15
TOL_Z = 0.25   # 高度容差放宽：解码不要求高度很准，卡太严会一直"未到位"
LOOP_HZ = 20.0

# 掩码位：1/2/4=忽略 px/py/pz；8/16/32=忽略 vx/vy/vz；64/128/256=忽略加速度；
#        512=力模式；1024=忽略 yaw；2048=忽略 yaw_rate
MASK_HOLD = 1 + 2 + 32 + 64 + 128 + 256 + 512 + 2048   # vx,vy=0 + pz  → 和她交接时一致
MASK_POS = 64 + 128 + 256 + 512 + 2048                 # px,py,pz + yaw

CAMERA_HFOV = 1.047       # 下视相机水平视场（反投影用；偏了改这里）


class VisionMission(object):
    (S0_WAIT, S1_HOLD, S2_GOTO_QR, S3_DECODE,
     S4_SCAN, S5_ALIGN, S6_LAND, S7_DONE, S_ABORT) = range(9)

    def __init__(self):
        self.state = self.S0_WAIT
        self.state_since = rospy.Time.now()

        self.pos = None
        self.yaw = 0.0
        # 【本工程接入新增】起飞点 z（首帧 odom）。odom 的 z 零点不在水平面上，
        # 下面所有"离地高度"都要加上这个偏移，否则会把飞机往地下压。
        self.z_offset = None
        self.mode = ""
        self.armed = False
        self.last_status = rospy.Time.now()

        self.handover = False
        self.qr_text = ""
        self.qr_time = rospy.Time(0)
        self.pad_seen = ""
        self.pad_time = rospy.Time(0)
        self.off_dx = 0.0
        self.off_dy = 0.0
        self.off_time = rospy.Time(0)

        self.target_pad = ""
        self.pad_index = 0
        self.decode_alt = DECODE_ALT
        self.decode_tries = 0
        self.scan_arrive_time = None
        self.t_enter = time.time()          # 进入当前状态的墙钟时刻
        self.last_land_try = 0.0            # 上次请求 AUTO.LAND 的墙钟时刻

        self.pub_sp = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=100)
        self.set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self._land_srv = None
        self._land_warned = False
        # 【本工程接入新增】告诉穿环节点"视觉已接管"：穿环节点收到后停止发设定点并退出，
        # 否则两个节点会同时往 /mavros/setpoint_raw/local 发指令。latch 保证不掉消息。
        self.pub_takeover = rospy.Publisher("/mission/vision_takeover", Bool,
                                            queue_size=1, latch=True)

        rospy.Subscriber("/mavros/local_position/odom", Odometry, self.odom_cb, queue_size=10)
        rospy.Subscriber("/mavros/state", State, self.state_cb, queue_size=10)
        # 交接信号：两个名字都订，不依赖 launch 里的 remap
        #   /mission/handover    —— 本工程里是「穿环 → 避障」的让位信号，
        #                           vision_mission.launch 会 remap 成 /mission/ring_done
        #   /mission/ring_done   —— 穿环节点发的「我穿完了」
        # 实测踩过坑：remap 没生效时只订 /mission/handover，永远收不到交接，卡在 state=0。
        rospy.Subscriber("/mission/handover", Bool, self.handover_cb, queue_size=1)
        rospy.Subscriber("/mission/ring_done", Bool, self.handover_cb, queue_size=1)
        rospy.Subscriber("/rosout", Log, self.rosout_cb, queue_size=50)
        rospy.Subscriber("/vision/qr_result", String, self.qr_cb, queue_size=1)
        rospy.Subscriber("/vision/pad_seen", String, self.pad_cb, queue_size=1)
        rospy.Subscriber("/vision/pad_offset", Point, self.offset_cb, queue_size=1)

        # 坐标（可被 launch 参数覆盖）
        global QR_POINT, PAD_POINTS
        QR_POINT, PAD_POINTS = load_coords()
        rospy.loginfo("目标坐标：二维码 %s，图片 %s", QR_POINT, PAD_POINTS)
        rospy.loginfo("vision_mission 就绪：等交接（/mission/handover 或 /rosout 的 HANDOVER_TO_VISION）")

    # ---------------- 回调 ----------------
    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.pos = (p.x, p.y, p.z)
        if self.z_offset is None:
            self.z_offset = p.z
            rospy.loginfo("起飞点 z = %.3f m（odom），后续高度命令都加这个偏移", p.z)
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)

    def state_cb(self, msg):
        self.mode = msg.mode
        self.armed = msg.armed

    def handover_cb(self, msg):
        if msg.data and not self.handover:
            self.handover = True
            rospy.loginfo("收到 /mission/handover = true")

    def rosout_cb(self, msg):
        """兜底：从日志里发现交接。

        必须同时满足三条，否则不认（防止旧日志/别的节点误触发）：
          1. 内容里有 HANDOVER_TO_VISION
          2. 日志来自飞行相关节点（名字含 avoidance / fly / mission）
          3. 日志是 3 秒内的（新鲜）
        """
        if self.handover or "HANDOVER_TO_VISION" not in msg.msg:
            return

        # 排除自己：本节点的初始化日志里也带这个词（实测会自我触发）
        name = (msg.name or "").lower()
        if "vision" in name:
            return

        # 必须是"以 HANDOVER_TO_VISION 开头"的日志，而不是随便提到这个词
        if not msg.msg.strip().startswith("HANDOVER_TO_VISION"):
            return

        if not any(k in name for k in ("avoidance", "fly", "mission")):
            rospy.logwarn_throttle(5.0, "忽略来自 %s 的 HANDOVER 日志（不是飞行节点）", msg.name)
            return

        age = (rospy.Time.now() - msg.header.stamp).to_sec()
        if age < -1.0 or age > 3.0:
            rospy.logwarn_throttle(5.0, "忽略过期的 HANDOVER 日志（%.1f 秒前）", age)
            return

        self.handover = True
        rospy.loginfo("从 /rosout 检测到 HANDOVER_TO_VISION（来源 %s，%.1f 秒前）", msg.name, age)

    def qr_cb(self, msg):
        if msg.data:
            self.qr_text = msg.data.strip().lower()
            self.qr_time = rospy.Time.now()

    def pad_cb(self, msg):
        if msg.data:
            self.pad_seen = msg.data.strip().lower()
            self.pad_time = rospy.Time.now()

    def offset_cb(self, msg):
        self.off_dx, self.off_dy = msg.x, msg.y
        self.off_time = rospy.Time.now()

    # ---------------- 工具 ----------------
    def enter(self, state, note=""):
        rospy.loginfo(">>> 状态 %d %s", state, note)
        self.state = state
        self.state_since = rospy.Time.now()
        self.t_enter = time.time()

    def in_state(self):
        # 【修复】原本用 rospy.Time（仿真时间）。实测日志里有
        # "TM : Time jump detected"，仿真时间会跳，超时判断会失效（甚至为负）。
        # 改用墙钟，保证超时一定可靠。
        return time.time() - self.t_enter

    @staticmethod
    def fresh(t, timeout):
        return (rospy.Time.now() - t).to_sec() < timeout

    def arrived(self, target, tol_xy=TOL_XY, tol_z=TOL_Z):
        if self.pos is None:
            return False
        return (abs(self.pos[0] - target[0]) < tol_xy
                and abs(self.pos[1] - target[1]) < tol_xy
                and abs(self.pos[2] - target[2]) < tol_z)

    def alt(self, rel):
        """把"离地相对高度"换算成 odom 里的绝对 z。

        odom 的 z 零点不是地面（实测每次启动可能不同），所以 CRUISE_ALT 这类
        常量只能当"离地高度"用，必须加上起飞点的 z 偏移。
        """
        return (self.z_offset if self.z_offset is not None else 0.0) + rel

    def publish_hold(self):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = MASK_HOLD
        sp.velocity.x = 0.0
        sp.velocity.y = 0.0
        sp.position.z = self.alt(CRUISE_ALT)
        sp.yaw = 0.0
        self.pub_sp.publish(sp)

    def publish_pos(self, x, y, z):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = MASK_POS
        sp.position.x = x
        sp.position.y = y
        sp.position.z = z
        sp.yaw = 0.0
        self.pub_sp.publish(sp)

    def land_request(self):
        self.last_land_try = time.time()
        try:
            r = self.set_mode(SetModeRequest(custom_mode="AUTO.LAND"))
            rospy.loginfo("AUTO.LAND 已下发（mode_sent=%s）", getattr(r, "mode_sent", "?"))
        except Exception as e:      # noqa: BLE001
            rospy.logwarn("AUTO.LAND 失败：%s", e)

    def cmd_land(self):
        """AUTO.LAND 切不过去时的兜底：直接调 mavros 的降落服务"""
        try:
            if self._land_srv is None:
                from mavros_msgs.srv import CommandTOL
                rospy.wait_for_service("/mavros/cmd/land", timeout=3.0)
                self._land_srv = rospy.ServiceProxy("/mavros/cmd/land", CommandTOL)
            r = self._land_srv()
            rospy.loginfo_throttle(3.0, "/mavros/cmd/land 返回 success=%s", getattr(r, "success", "?"))
        except Exception as e:      # noqa: BLE001
            rospy.logwarn_throttle(3.0, "/mavros/cmd/land 不可用：%s", e)

    # ---------------- 主循环 ----------------
    def spin(self):
        rate = rospy.Rate(LOOP_HZ)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()

    def status_log(self):
        """每 2 秒打印飞控状态与位置，用来判断"没飞到位"是哪一类问题。

        【本工程修复】原写法是 `if not self.fresh(self.last_status, 2.0): return`，
        条件反了 —— fresh() 在"距上次打印不到 2 秒"时返回 True，于是它每帧都打印，
        日志被 20 Hz 的 [状态] 刷满。改成"没到 2 秒就直接返回"。
        """
        if (rospy.Time.now() - self.last_status).to_sec() < 2.0:
            return
        self.last_status = rospy.Time.now()
        pos = "(%.2f, %.2f, %.2f)" % self.pos if self.pos else "None"
        rospy.loginfo("[状态] state=%d mode=%s armed=%s pos=%s",
                      self.state, self.mode, self.armed, pos)

    def step(self):
        self.status_log()
        s = self.state

        if s == self.S0_WAIT:
            if self.handover and self.pos is not None:
                # 【本工程接入新增】先通知穿环节点让出控制权，再开始发设定点
                self.pub_takeover.publish(Bool(data=True))
                rospy.loginfo("已通知穿环节点让出控制权（/mission/vision_takeover）")
                self.enter(self.S1_HOLD, "（无缝保持 1 秒）")
            return

        if s == self.S1_HOLD:
            self.publish_hold()
            if self.in_state() > 1.0:
                self.enter(self.S2_GOTO_QR, "→ 飞向二维码 (%.1f, %.1f)" % QR_POINT)
            return

        if s == self.S2_GOTO_QR:
            tgt = (QR_POINT[0], QR_POINT[1], self.alt(self.decode_alt))
            self.publish_pos(*tgt)
            if self.arrived(tgt):
                self.enter(self.S3_DECODE, "（已到二维码上方）")
            elif self.in_state() > 25.0:
                rospy.logwarn("飞向二维码超时 %.1f s", self.in_state())
                self.enter(self.S3_DECODE, "（超时，就地尝试解码）")
            return

        if s == self.S3_DECODE:
            self.publish_pos(QR_POINT[0], QR_POINT[1], self.alt(self.decode_alt))
            if self.fresh(self.qr_time, 10.0) and self.qr_text:
                self.target_pad = self.qr_text
                rospy.loginfo("二维码解出：%s", self.qr_text)
                self.enter(self.S4_SCAN, "（开始扫描三张图片）")
                return
            if self.in_state() > 15.0:
                self.decode_tries += 1
                if self.decode_tries == 1:
                    self.decode_alt = DECODE_ALT_RETRY
                    rospy.loginfo("解码失败，降到 %.1f m 重试", self.decode_alt)
                    self.state_since = rospy.Time.now()
                else:
                    rospy.logerr("两次解码都失败，中止")
                    self.enter(self.S_ABORT, "（解码失败）")
            return

        if s == self.S4_SCAN:
            if self.pad_index >= len(PAD_POINTS):
                rospy.logerr("三张都扫过，没找到 %s", self.target_pad)
                self.enter(self.S_ABORT, "（没找到目标 pad）")
                return
            px, py = PAD_POINTS[self.pad_index]
            self.publish_pos(px, py, self.alt(SCAN_ALT))

            if self.arrived((px, py, self.alt(SCAN_ALT)), tol_xy=0.20):
                if self.scan_arrive_time is None:
                    self.scan_arrive_time = rospy.Time.now()
                waited = (rospy.Time.now() - self.scan_arrive_time).to_sec()
                if self.fresh(self.off_time, 2.0) and self.pad_seen == self.target_pad:
                    rospy.loginfo("在 (%.1f, %.1f) 认出 %s", px, py, self.target_pad)
                    self.enter(self.S5_ALIGN, "（开始对准）")
                    return
                if waited > 3.0:
                    rospy.loginfo("(%.1f, %.1f) 看到 %s，不是目标，下一个",
                                  px, py, self.pad_seen or "无")
                    self.pad_index += 1
                    self.scan_arrive_time = None
                    return
            else:
                self.scan_arrive_time = None
            return

        if s == self.S5_ALIGN:
            px, py = PAD_POINTS[self.pad_index]
            cx = cy = 0.0
            if self.fresh(self.off_time, 1.0):
                width_m = 2.0 * ALIGN_ALT * math.tan(CAMERA_HFOV / 2.0)
                height_m = width_m * 0.75
                cx = -self.off_dy * height_m     # 图像下 → 机身 -x
                cy = -self.off_dx * width_m      # 图像右 → 机身 -y
            self.publish_pos(px + cx, py + cy, self.alt(ALIGN_ALT))

            aligned = (self.fresh(self.off_time, 1.0)
                       and abs(self.off_dx) < 0.03 and abs(self.off_dy) < 0.03)
            if aligned:
                rospy.loginfo("对准完成（%.3f, %.3f），开始降落", self.off_dx, self.off_dy)
                self.enter(self.S6_LAND, "（缓降）")
            elif self.in_state() > 20.0:
                rospy.logwarn("对准超时（%.3f, %.3f），直接降落", self.off_dx, self.off_dy)
                self.enter(self.S6_LAND, "（对准超时）")
            return

        if s == self.S6_LAND:
            px, py = PAD_POINTS[self.pad_index]

            # 【修复】用「相对高度」而不是 odom 绝对值。odom 的 z 零点每次启动都不同，
            # 而且会漂（实测进 S6 后 z 从 1.00 缓慢升到 1.35）。
            rel_alt = (self.pos[2] - self.z_offset) if (self.pos and self.z_offset is not None) \
                else CRUISE_ALT

            # 命令高度：每拍降 0.15 m/s，但不低于 0.22 m
            self.publish_pos(px, py, self.alt(max(rel_alt - 0.15 / LOOP_HZ, 0.22)))

            # 【修复】双条件：相对高度够低 **或** 已经磨了 8 秒，都必须落地
            if rel_alt <= 0.35:
                rospy.loginfo("已降到相对高度 %.2f m，切 AUTO.LAND", rel_alt)
                self.land_request()
                self.enter(self.S7_DONE, "（完成）")
            elif self.in_state() > 8.0:
                rospy.logwarn("降落已用 %.1f s（相对高度 %.2f m），强制 AUTO.LAND",
                              self.in_state(), rel_alt)
                self.land_request()
                self.enter(self.S7_DONE, "（超时强制）")
            return

        if s == self.S7_DONE:
            # 【修复】落地阶段**不再发任何 setpoint**：OFFBOARD 里持续发位置点会一直
            # 按着飞机，AUTO.LAND 可能被顶回来。这里只检查模式、必要时重发。
            if self.mode == "AUTO.LAND":
                rospy.loginfo_throttle(3.0, "AUTO.LAND 生效中，armed=%s", self.armed)
                return

            now = time.time()
            if now - self.t_enter > 6.0:
                if not getattr(self, "_land_warned", False):
                    rospy.logerr("AUTO.LAND 6 秒未生效（mode=%s），改用 /mavros/cmd/land", self.mode)
                    self._land_warned = True
                self.cmd_land()
                return

            if now - self.last_land_try > 2.0:
                rospy.logwarn("AUTO.LAND 未生效（当前 mode=%s），重发", self.mode)
                self.land_request()
            return

        if s == self.S_ABORT:
            rospy.logwarn_throttle(3.0, "任务中止：保持当前位置悬停，请手动接管")
            if self.pos:
                self.publish_pos(self.pos[0], self.pos[1], self.pos[2])
            return


def main():
    rospy.init_node("vision_mission")
    VisionMission().spin()


if __name__ == "__main__":
    main()
