// =============================================================================
// ring_pass.hpp —— 穿环动作（自包含，调一次就能完成"找环→对准→穿越→交接"）
//
// 依赖：只有 PCL + ROS + mavros_msgs
// 不依赖任何工程内的全局变量，可以接到任何状态机里。
//
// -----------------------------------------------------------------------------
// 用法（在避障结束后调用一次）：
//
//   #include <ring_detect.h>
//   #include <ring_pass.hpp>
//
//   // 你的点云回调里存一份最新点云（世界系）：
//   //   pcl::PointCloud<pcl::PointXYZ> latest_cloud;
//
//   ring_task::Options opt;
//   opt.takeoff_z = init_position_z_take_off;   // 起飞点 z（odom）
//   bool done = ring_task::run(latest_cloud,
//                              local_pos,          // geometry_msgs::PoseStamped
//                              yaw,                // 当前航向 [rad]
//                              mavros_setpoint_pos_pub,
//                              opt);
//   // done == true 后，飞机悬停在环后 1.5 m 处，可继续视觉任务
//
// -----------------------------------------------------------------------------
// 内部流程与防护：
//   (0) 高度对准：主动飞到 起飞点 + 1.2 m（环心高度），不依赖避障飞多高
//   (1) 找环    ：0.10 m/s 慢速前移，边飞边检测
//   (2) 对准    ：保持 1.2 m 安全距离，横向速度纠偏，连续 2 帧满足才算对准
//   (3) 穿越    ：|dy| < 0.30 才允许前进（防止从环边间隙硬挤）
//   (4) 收尾    ：穿到环后 1.5 m 停住，保持悬停交给视觉
// =============================================================================

#pragma once

#include <cmath>
#include <cstdio>

#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/PositionTarget.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <ros/ros.h>

#include "ring_detect.h"

namespace ring_task {

struct Options {
  float takeoff_z    = 0.0f;   // 起飞点高度（odom z），用于算"离地高度"
  float altitude_rel = 1.20f;  // 环心离地高度 [m]
  float search_y     = -0.50f; // 环区中心（odom y），搜索前先横移到这里
  float standoff     = 1.20f;  // 对准时与环平面保持的距离 [m]
  float pass_extra   = 1.50f;  // 穿过后再多飞 [m]
  float v_search     = 0.10f;  // 找环时前移速度
  float v_forward    = 0.25f;  // 穿越速度
  float v_lat_max    = 0.20f;  // 横向纠偏最大速度
  float tol_dy       = 0.10f;  // 对准判据（横向）
  float tol_dz       = 0.08f;  // 对准判据（高度）
  float advance_dy   = 0.30f;  // 允许前进的横向偏差上限
  int   find_iters   = 400;    // 找环最多迭代次数（10 Hz）
  int   align_iters  = 200;    // 对准最多迭代次数
  bool  verbose      = true;
};

namespace detail {

inline void log(bool verbose, const char* fmt, double a = 0, double b = 0, double c = 0) {
  if (!verbose) return;
  char buf[256];
  std::snprintf(buf, sizeof(buf), fmt, a, b, c);
  ROS_INFO("%s", buf);
}

// 发一个"xy 速度 + z 位置"的设定点（与第五关避障段同一种做法）
inline void publishVelocityZ(ros::Publisher& pub, float vx, float vy, float z,
                             float yaw = 0.0f) {
  mavros_msgs::PositionTarget sp;
  sp.header.stamp = ros::Time::now();
  // 忽略 px,py / vz / 加速度 / 力 / yaw_rate -> 使用 vx,vy,position.z,yaw
  sp.type_mask = 1 + 2 + 32 + 64 + 128 + 256 + 512 + 2048;
  sp.coordinate_frame = 1;  // ENU
  sp.position.z = z;
  sp.velocity.x = vx;
  sp.velocity.y = vy;
  sp.yaw = yaw;
  pub.publish(sp);
}

// 环尺寸合理性（内径 1.0x0.75 + 框厚 0.105 -> 宽约 1.21 高约 0.96）
inline bool sizeOk(const ring_detect::Result& r) {
  if (!r.valid) return false;
  if (r.width  < 0.85f || r.width  > 1.45f) return false;
  if (r.height < 0.55f || r.height > 1.30f) return false;
  return true;
}

}  // namespace detail

// 主流程：返回 true 表示处理完毕（穿过去 或 主动放弃），可以继续后续任务
inline bool run(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                const geometry_msgs::PoseStamped& pose,
                double yaw,
                ros::Publisher& setpoint_pub,
                const Options& opt = Options()) {
  ros::Rate rate(10);
  const float z_ring = opt.takeoff_z + opt.altitude_rel;

  // ---------------- (0) 高度对准 ----------------
  detail::log(opt.verbose, "RING_HEIGHT_ALIGN target z=%.2f", z_ring);
  for (int i = 0; i < 100 && ros::ok(); ++i) {
    ros::spinOnce();
    detail::publishVelocityZ(setpoint_pub, 0.0f, 0.0f, z_ring);
    if (std::fabs(pose.pose.position.z - z_ring) < 0.15f) break;
    rate.sleep();
  }
  detail::log(opt.verbose, "RING_HEIGHT_READY z=%.2f", pose.pose.position.z);

  // ---------------- (0b) 横向对准：先到环区中心 ----------------
  // 环的 y 只在 odom [-1.3, 0.3] 之间；内墙在 +1.0 / -2.1。
  // 先把飞机挪到环区中心，后面用更窄的横向窗口就能把墙排除掉。
  for (int i = 0; i < 80 && ros::ok(); ++i) {
    ros::spinOnce();
    const float ey = opt.search_y - pose.pose.position.y;
    if (std::fabs(ey) < 0.15f) break;
    float vy = 0.6f * ey;
    if (vy >  0.20f) vy =  0.20f;
    if (vy < -0.20f) vy = -0.20f;
    detail::publishVelocityZ(setpoint_pub, 0.0f, vy, z_ring);
    rate.sleep();
  }
  detail::log(opt.verbose, "RING_LATERAL_READY y=%.2f", pose.pose.position.y);

  // ---------------- (1) 找环 ----------------
  ring_detect::Result ring;
  bool found = false;
  for (int i = 0; i < opt.find_iters && ros::ok(); ++i) {
    ros::spinOnce();
    const float cx = pose.pose.position.x;
    const float cy = pose.pose.position.y;

    ring = ring_detect::detect(cloud, cx, cy, z_ring, static_cast<float>(yaw),
                               0.5f, 8.0f, 1.3f, 1.0f, 0.35f, 12);
    if (detail::sizeOk(ring)) {
      found = true;
      detail::log(opt.verbose, "RING_FOUND x=%.2f y=%.2f z=%.2f", ring.x, ring.y, ring.z);
      break;
    }
    detail::publishVelocityZ(setpoint_pub, opt.v_search, 0.0f, z_ring);
    rate.sleep();
  }

  if (!found) {
    ROS_WARN("ring_pass: 没找到环，跳过穿环");
    return true;   // 不终止任务，交给后续流程
  }

  // ---------------- (2) 对准（保持安全距离）----------------
  int stable_cnt = 0;
  for (int i = 0; i < opt.align_iters && ros::ok(); ++i) {
    ros::spinOnce();
    const float cx = pose.pose.position.x;
    const float cy = pose.pose.position.y;
    const float cz = pose.pose.position.z;

    if (i % 5 == 0) {
      ring_detect::Result r2 = ring_detect::detect(cloud, cx, cy, z_ring,
                                                   static_cast<float>(yaw),
                                                   0.2f, 8.0f, 1.3f, 1.0f, 0.35f, 12);
      if (detail::sizeOk(r2)) ring = r2;
    }

    const float ey = ring.y - cy;
    const float ez = ring.z - cz;

    if (std::fabs(ey) < opt.tol_dy && std::fabs(ez) < opt.tol_dz) {
      if (++stable_cnt >= 2) {
        detail::log(opt.verbose, "RING_ALIGNED dy=%.3f dz=%.3f", ey, ez);
        break;
      }
    } else {
      stable_cnt = 0;
    }

    // 横向：比例控制 + 限幅
    float vy = 0.8f * ey;
    if (vy >  opt.v_lat_max) vy =  opt.v_lat_max;
    if (vy < -opt.v_lat_max) vy = -opt.v_lat_max;

    // 前向：保持安全距离（太近先后退，太远慢慢靠近）
    float vx = 0.0f;
    if (ring.forward < opt.standoff - 0.30f)      vx = -0.15f;
    else if (ring.forward > opt.standoff + 0.60f) vx =  0.12f;

    detail::publishVelocityZ(setpoint_pub, vx, vy, ring.z);
    rate.sleep();
  }

  // ---------------- (3) 穿越（没对准不前进）----------------
  detail::log(opt.verbose, "RING_PASS_START x=%.2f", ring.x);
  const float pass_target_x = ring.x + opt.pass_extra + 1.0f;  // 环心 + 1.0 + 额外
  int stuck_cnt = 0;
  float max_dy = 0.0f;

  for (int i = 0; i < 600 && ros::ok(); ++i) {
    ros::spinOnce();
    const float cx = pose.pose.position.x;
    const float cy = pose.pose.position.y;

    if (cx > pass_target_x) {
      detail::log(opt.verbose, "RING_PASS_DONE max_dy=%.2f", max_dy);
      break;
    }

    const float dy = ring.y - cy;
    if (std::fabs(dy) > max_dy) max_dy = std::fabs(dy);

    float vy = 0.8f * dy;
    if (vy >  opt.v_lat_max) vy =  opt.v_lat_max;
    if (vy < -opt.v_lat_max) vy = -opt.v_lat_max;

    const bool aligned_enough = (std::fabs(dy) < opt.advance_dy);
    const float vx = aligned_enough ? opt.v_forward : 0.0f;

    // 偏差长期不收敛 -> 放弃，避免卡死
    if (!aligned_enough) {
      if (++stuck_cnt > 80) {
        ROS_WARN("ring_pass: 横向偏差长时间过大 (%.2f m)，放弃穿越", dy);
        break;
      }
    } else {
      stuck_cnt = 0;
    }

    detail::publishVelocityZ(setpoint_pub, vx, vy, ring.z);
    rate.sleep();
  }

  if (max_dy > 0.35f) ROS_WARN("ring_pass: 穿越时最大横向偏差 %.2f m，可能擦框", max_dy);

  // ---------------- (4) 收尾：保持悬停，交给视觉 ----------------
  detail::log(opt.verbose, "HANDOVER_TO_VISION x=%.2f", pose.pose.position.x);
  for (int i = 0; i < 100 && ros::ok(); ++i) {
    ros::spinOnce();
    detail::publishVelocityZ(setpoint_pub, 0.0f, 0.0f, z_ring);
    rate.sleep();
  }
  return true;
}

}  // namespace ring_task
