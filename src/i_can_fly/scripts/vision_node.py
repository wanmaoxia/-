#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vision_node.py —— 第五关 / 视觉节点（v4：ORB 特征识别 + 目标定位，调参版）

v2 → v3 的改动（重要）：
  模板匹配（matchTemplate）在"只看得到 pad 局部 + Gazebo 渲染偏暗"时完全失效
  （实测最高分只有 0.52，doubao/qianwen 还会互相反超）。
  改成 ORB 特征点 + 单应变换后，同一帧上 doubao 的内点数是 205，其余两个只有 10/18，
  区分度 10 倍以上 —— 这才是能用的方法。

职责（只做感知，不做飞行）：
  1. 订阅下视相机 /usb_cam/image_raw 和飞机位姿 /mavros/local_position/odom
  2. 解二维码 → doubao / qianwen / pangu
  3. ORB 识别画面里是哪张 pad，并用单应变换算出 pad 中心在画面中的位置
  4. 反投影成地面 local ENU 坐标发给状态机

发布的话题：
  /vision/qr_result     std_msgs/String        解出的字符串（连续 3 帧一致，latch）
  /vision/pad_seen      std_msgs/String        看到的 pad 名字（变化时发，latch）
  /vision/pad_offset    geometry_msgs/Point    归一化偏差：x>0 右，y>0 下，z=内点数
  /vision/pad_target    geometry_msgs/PoseStamped   pad 在地面的 local ENU 坐标（z=0）
  /vision/debug_image   sensor_msgs/Image      标注画面
"""

import os
import time

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String

# ---------- 参数 ----------
PROCESS_HZ = 10.0
CONFIRM_N = 3                 # 二维码连续帧数
PAD_NAMES = ("doubao", "qianwen", "pangu")
TPL_SIZE = 512                # 模板统一缩到 512×512 再提特征（1024 反而点数变少）
MIN_INLIERS = 20              # 少于这个内点数认为没看到 pad
CONFIDENT_RATIO = 2.0         # 最佳内点数要是第二名的 2 倍以上才算确定
RATIO_TEST = 0.75             # ORB 匹配的 Lowe ratio

CAMERA_HFOV = 1.047           # 相机水平视场（写的是 60°，实际渲染看起来更宽，反投影时按实测校正）

# 图像轴 → 机体系轴符号（第一次飞行对照后如方向反了就改）
SIGN_BODY_X = -1.0
SIGN_BODY_Y = -1.0


class VisionNode(object):
    def __init__(self):
        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector()

        # 提前把"二维码解不出来"的原因说清楚，别等飞到二维码上方才发现
        rospy.loginfo("OpenCV %s", cv2.__version__)
        if not hasattr(self.qr_detector, "detectAndDecodeMulti"):
            rospy.logerr("这版 OpenCV 太老（%s）：没有 detectAndDecodeMulti（4.3+ 才有），"
                         "且系统自带的 4.2 没链接 QUIRC，二维码只能定位、不能解码。"
                         "请装 pip 版： pip3 install --user 'opencv-contrib-python<4.11' 'numpy<2'",
                         cv2.__version__)

        self.pos = None
        self.yaw = 0.0

        # ORB
        # ORB 参数：默认 fastThreshold=20 太严，会把 pangu 那种'纹理平'的模板几乎全过滤掉
        # （实测 pangu 模板特征点从 53 提升到 1125），所以降到 5。
        self.orb = cv2.ORB_create(nfeatures=3000, fastThreshold=5, edgeThreshold=15)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

        self.templates = {}          # name -> (gray, kp, des)
        self.load_templates()
        rospy.loginfo("ORB 模板加载 %d 张：%s", len(self.templates),
                      ", ".join(self.templates) or "（无）")

        self.qr_hist = []
        self.last_qr = ""
        self.last_pad = ""
        self.last_proc = 0.0
        self.got_first = False
        self.frame_count = 0
        self.dbg_count = 0

        self.pub_qr = rospy.Publisher("/vision/qr_result", String, queue_size=1, latch=True)
        self.pub_pad = rospy.Publisher("/vision/pad_seen", String, queue_size=1, latch=True)
        self.pub_off = rospy.Publisher("/vision/pad_offset", Point, queue_size=1)
        self.pub_tgt = rospy.Publisher("/vision/pad_target", PoseStamped, queue_size=1)
        self.pub_dbg = rospy.Publisher("/vision/debug_image", Image, queue_size=1)

        rospy.Subscriber("/mavros/local_position/odom", Odometry, self.odom_cb, queue_size=10)
        rospy.Subscriber("/usb_cam/image_raw", Image, self.image_cb, queue_size=1)
        rospy.loginfo("vision_node 就绪（v4：ORB + 单应定位），等待图像 /usb_cam/image_raw")

    # ---------------- 位姿 ----------------
    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.pos = (p.x, p.y, p.z)
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = float(np.arctan2(siny, cosy))

    # ---------------- 模板 ----------------
    def load_templates(self):
        try:
            import rospkg
            pkg = rospkg.RosPack().get_path("airhust_complete_mission")
        except Exception as e:      # noqa: BLE001
            rospy.logwarn("找不到 airhust_complete_mission 包（%s）", e)
            return

        for name in PAD_NAMES:
            path = os.path.join(pkg, "models", "pad_" + name,
                                "materials", "textures", "pad_%s.png" % name)
            if not os.path.exists(path):
                rospy.logwarn("缺模板：%s", path)
                continue
            g = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if g is None:
                continue
            g = cv2.resize(g, (TPL_SIZE, TPL_SIZE), interpolation=cv2.INTER_AREA)
            kp, des = self.orb.detectAndCompute(g, None)
            if des is None:
                rospy.logwarn("模板 %s 提不出特征点", name)
                continue
            self.templates[name] = (g, kp, des)
            rospy.loginfo("  模板 %s: %d 个特征点", name, len(kp))

    # ---------------- 主回调 ----------------
    def image_cb(self, msg):
        now = time.time()
        if now - self.last_proc < 1.0 / PROCESS_HZ:
            return
        self.last_proc = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:      # noqa: BLE001
            rospy.logwarn_throttle(2.0, "图像转换失败：%s", e)
            return

        self.frame_count += 1
        if not self.got_first:
            self.got_first = True
            rospy.loginfo("收到第一帧图像：%dx%d", frame.shape[1], frame.shape[0])
        elif self.frame_count % 50 == 0:
            rospy.loginfo("已处理 %d 帧", self.frame_count)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        canvas = frame.copy()
        h, w = gray.shape

        # ---- 1) 二维码 ----
        text, qr_pts = self.decode_qr(gray)
        if qr_pts is not None:
            cv2.polylines(canvas, [qr_pts.astype(np.int32)], True, (0, 0, 255), 2)
        if text:
            cv2.putText(canvas, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (0, 0, 255), 2, cv2.LINE_AA)
            self.on_qr(text)

        # ---- 2) ORB 识别 pad ----
        if self.templates:
            name, inliers, center, quad = self.recognize_pad(gray)
            if name is not None:
                self.on_pad(name, inliers, center, quad, canvas)

        # ---- 3) 调试图 ----
        try:
            dbg = Image()
            dbg.header.stamp = rospy.Time.now()
            dbg.header.frame_id = "usb_cam"
            dbg.height = canvas.shape[0]
            dbg.width = canvas.shape[1]
            dbg.encoding = "bgr8"
            dbg.is_bigendian = 0
            dbg.step = canvas.shape[1] * 3
            dbg.data = np.ascontiguousarray(canvas).tobytes()
            self.pub_dbg.publish(dbg)
            self.dbg_count += 1
            if self.dbg_count == 1:
                rospy.loginfo("debug_image 开始发布（%dx%d）", dbg.width, dbg.height)
        except Exception as e:      # noqa: BLE001
            rospy.logwarn_throttle(2.0, "debug_image 发布失败：%s: %s", type(e).__name__, e)

    # ---------------- 二维码 ----------------
    def decode_qr(self, gray):
        # detectAndDecodeMulti 是 OpenCV 4.3+ 才有的接口。
        # Ubuntu 20.04 自带的 OpenCV 4.2 没有它，而且 4.2 编译时没链接 QUIRC，
        # 二维码只能定位不能解码 —— 必须用 pip 装的 opencv-contrib-python。
        # 这里做兼容：没有多码接口就退回单码，并把原因说清楚，不要每帧刷 traceback。
        if hasattr(self.qr_detector, "detectAndDecodeMulti"):
            ok, texts, points, _ = self.qr_detector.detectAndDecodeMulti(gray)
            if ok and points is not None:
                for i, t in enumerate(texts):
                    if t:
                        return t, points[i].reshape(4, 2)
        text, p, _ = self.qr_detector.detectAndDecode(gray)
        if text:
            return text, (p.reshape(4, 2) if p is not None else None)
        return "", None

    def on_qr(self, text):
        self.qr_hist.append(text)
        if len(self.qr_hist) > CONFIRM_N:
            self.qr_hist.pop(0)
        if len(self.qr_hist) == CONFIRM_N and len(set(self.qr_hist)) == 1:
            if text != self.last_qr:
                self.last_qr = text
                self.pub_qr.publish(String(data=text))
                rospy.loginfo("[视觉] 二维码解码确认：%s", text)

    # ---------------- ORB 识别 ----------------
    def recognize_pad(self, gray):
        """返回 (名字, 内点数, 中心(cx,cy), 四角) —— 不确定时名字为 None。"""
        kp, des = self.orb.detectAndCompute(gray, None)
        if des is None or len(kp) < 20:
            return None, 0, None, None

        scores = []
        for name, (tpl, kp_t, des_t) in self.templates.items():
            matches = self.matcher.knnMatch(des_t, des, k=2)
            good = []
            for pair in matches:
                if len(pair) == 2 and pair[0].distance < RATIO_TEST * pair[1].distance:
                    good.append(pair[0])
            if len(good) < 10:
                scores.append((name, len(good), None, None))
                continue

            src = np.float32([kp_t[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
            dst = np.float32([kp[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
            H, mask = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
            if H is None:
                scores.append((name, 0, None, None))
                continue

            inl = int(mask.sum()) if mask is not None else len(good)
            center = cv2.perspectiveTransform(
                np.float32([[[TPL_SIZE / 2.0, TPL_SIZE / 2.0]]]), H)[0][0]
            corners = cv2.perspectiveTransform(
                np.float32([[[0, 0], [TPL_SIZE, 0], [TPL_SIZE, TPL_SIZE], [0, TPL_SIZE]]]), H)[0]
            scores.append((name, inl, (float(center[0]), float(center[1])), corners))

        scores.sort(key=lambda x: -x[1])
        best = scores[0]
        second = scores[1] if len(scores) > 1 else (None, 0, None, None)

        if best[1] < MIN_INLIERS:
            return None, best[1], None, None
        if second[1] > 0 and best[1] < CONFIDENT_RATIO * second[1]:
            rospy.loginfo_throttle(2.0, "[视觉] 不确定：%s(%d) vs %s(%d)",
                                   best[0], best[1], second[0], second[1])
            return None, best[1], None, None
        return best[0], best[1], best[2], best[3]

    # ---------------- 结果处理 ----------------
    def on_pad(self, name, inliers, center, quad, canvas):
        h, w = canvas.shape[:2]
        cx, cy = center
        dx = cx / float(w) - 0.5      # 归一化，右为正
        dy = cy / float(h) - 0.5      # 下为正

        self.pub_off.publish(Point(x=dx, y=dy, z=float(inliers)))

        # ---- 反投影到地面 ----
        if self.pos is not None and self.pos[2] > 0.2:
            alt = self.pos[2]
            width_m = 2.0 * alt * np.tan(CAMERA_HFOV / 2.0)
            height_m = width_m * (float(h) / float(w))
            bx = SIGN_BODY_X * dy * height_m
            by = SIGN_BODY_Y * dx * width_m
            cyaw, syaw = np.cos(self.yaw), np.sin(self.yaw)
            wx = self.pos[0] + bx * cyaw - by * syaw
            wy = self.pos[1] + bx * syaw + by * cyaw

            tgt = PoseStamped()
            tgt.header.stamp = rospy.Time.now()
            tgt.header.frame_id = "map"
            tgt.pose.position.x = wx
            tgt.pose.position.y = wy
            tgt.pose.position.z = 0.0
            tgt.pose.orientation.w = 1.0
            self.pub_tgt.publish(tgt)

            cv2.putText(canvas, "pad=(%.2f,%.2f)" % (wx, wy), (10, h - 42),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
            rospy.loginfo_throttle(1.0,
                                   "[视觉] %s 内点 %d 偏差(%.3f,%.3f) → 地面 (%.2f, %.2f)",
                                   name, inliers, dx, dy, wx, wy)

        # ---- 画 ----
        if quad is not None:
            cv2.polylines(canvas, [quad.astype(np.int32)], True, (0, 255, 0), 2)
        cv2.circle(canvas, (int(cx), int(cy)), 6, (0, 255, 0), -1)
        cv2.putText(canvas, "%s inl=%d" % (name, inliers), (10, h - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)

        if name != self.last_pad:
            self.last_pad = name
            self.pub_pad.publish(String(data=name))
            rospy.loginfo("[视觉] 确认看到 %s（内点 %d）", name, inliers)


def main():
    rospy.init_node("vision_node")
    VisionNode()
    rospy.spin()


if __name__ == "__main__":
    main()
