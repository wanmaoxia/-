// =============================================================================
// ring_node.cpp —— 第五关「穿环」独立节点
//
// 与避障节点（avoidance_node）的分工：
//   避障节点：起飞到 1.2 m 悬停 3 s -> 降到巡航高度 -> 人工势场穿过柱阵
//             -> 到达交换点 -> 发 /mission/avoidance_done (latch)
//             -> 原地悬停，等收到 /mission/handover 后停止发布并退出
//   本节点  ：等 /mission/avoidance_done -> 发 /mission/handover 接收控制权
//             -> 高度对准到环心 1.2 m -> 找环 -> 对准 -> 穿过 -> 悬停等视觉
//
// 时序上唯一要小心的是「交接空档」：
//   PX4 在 OFFBOARD 模式下如果 ~1 s 收不到设定点会触发 offboard 失效，
//   所以发完 handover 只等 handover_delay（默认 0.4 s）就必须接管发布。
//
// 订阅：cloud_topic          sensor_msgs/PointCloud2  （默认 /livox/points_world，odom 系）
//       /mavros/local_position/odom  nav_msgs/Odometry
//       done_topic           std_msgs/Bool            （默认 /mission/avoidance_done，latch）
//       vision_takeover_topic std_msgs/Bool           （默认 /mission/vision_takeover，视觉接管后退出）
// 发布：/mavros/setpoint_raw/local  mavros_msgs/PositionTarget
//       handover_topic        std_msgs/Bool           （默认 /mission/handover，latch）
//       /mission/ring_done    std_msgs/Bool           （latch，给视觉段用）
//
// 注意：本节点不负责解锁 / 切 OFFBOARD，这两件事由避障节点在起飞前完成。
// =============================================================================

#include <cmath>
#include <limits>
#include <string>

#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>

#include "ring_detect.h"
#include "ring_pass.hpp"

namespace {

pcl::PointCloud<pcl::PointXYZ> latest_cloud;
bool have_cloud = false;

// ring_pass.hpp 的签名收 const PoseStamped&，并且内部靠 ros::spinOnce() 刷新它，
// 所以这里必须是「被回调持续写入的全局对象」，不能传临时转换结果。
geometry_msgs::PoseStamped ring_pose;
double current_yaw = 0.0;
bool have_pose = false;

// 起飞点高度（odom z），给 ring_pass 算「离地 1.2 m」用
float init_position_z_take_off = 0.0f;
bool init_z_captured = false;

bool avoidance_done = false;
bool vision_takeover = false;

void odomCb(const nav_msgs::Odometry::ConstPtr& msg) {
  ring_pose.header = msg->header;
  ring_pose.pose = msg->pose.pose;
  have_pose = true;

  // 和避障节点保持同一套取法：跳过 odom 还没就绪时的 z=0 消息，
  // 否则两个节点记下的起飞点高度可能差 0.1 m。
  if (!init_z_captured && msg->pose.pose.position.z != 0.0) {
    init_position_z_take_off = static_cast<float>(msg->pose.pose.position.z);
    init_z_captured = true;
    ROS_INFO("ring_node: 起飞点 z = %.3f m（odom 系）", init_position_z_take_off);
  }

  const auto& q = msg->pose.pose.orientation;
  current_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                           1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  pcl::fromROSMsg(*msg, latest_cloud);
  have_cloud = !latest_cloud.empty();
}

void doneCb(const std_msgs::Bool::ConstPtr& msg) {
  if (msg->data && !avoidance_done) {
    ROS_INFO("ring_node: 收到避障完成信号，准备接手");
  }
  avoidance_done = msg->data;
}

void visionTakeoverCb(const std_msgs::Bool::ConstPtr& msg) {
  if (msg->data && !vision_takeover) {
    ROS_INFO("ring_node: 视觉节点已接管，准备停止发设定点");
  }
  vision_takeover = msg->data;
}

// 位置保持：绝对 x/y/z + yaw（与避障节点最后的悬停方式一致）
void publishHold(ros::Publisher& pub, const geometry_msgs::Point& p, double yaw) {
  mavros_msgs::PositionTarget sp;
  sp.header.stamp = ros::Time::now();
  sp.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;  // 位置 + yaw
  sp.coordinate_frame = 1;                                    // ENU
  sp.position.x = p.x;
  sp.position.y = p.y;
  sp.position.z = p.z;
  sp.yaw = yaw;
  pub.publish(sp);
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "ring_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string cloud_topic = "/livox/points_world";
  std::string done_topic = "/mission/avoidance_done";
  std::string handover_topic = "/mission/handover";
  std::string ring_done_topic = "/mission/ring_done";
  std::string vision_takeover_topic = "/mission/vision_takeover";
  bool wait_for_avoidance = true;
  double handover_delay = 0.4;

  pnh.param<std::string>("cloud_topic", cloud_topic, cloud_topic);
  pnh.param<std::string>("done_topic", done_topic, done_topic);
  pnh.param<std::string>("handover_topic", handover_topic, handover_topic);
  pnh.param<std::string>("ring_done_topic", ring_done_topic, ring_done_topic);
  pnh.param<std::string>("vision_takeover_topic", vision_takeover_topic,
                         vision_takeover_topic);
  pnh.param<bool>("wait_for_avoidance", wait_for_avoidance, wait_for_avoidance);
  pnh.param<double>("handover_delay", handover_delay, handover_delay);

  ring_task::Options opt;
  double takeoff_z = std::numeric_limits<double>::quiet_NaN();
  double v = 0.0;
  pnh.param<double>("takeoff_z", takeoff_z, takeoff_z);  // 不填则自动取首帧 odom z
  if (pnh.getParam("altitude_rel", v)) opt.altitude_rel = static_cast<float>(v);
  if (pnh.getParam("standoff", v)) opt.standoff = static_cast<float>(v);
  if (pnh.getParam("pass_extra", v)) opt.pass_extra = static_cast<float>(v);
  if (pnh.getParam("v_search", v)) opt.v_search = static_cast<float>(v);
  if (pnh.getParam("v_forward", v)) opt.v_forward = static_cast<float>(v);
  if (pnh.getParam("v_lat_max", v)) opt.v_lat_max = static_cast<float>(v);
  if (pnh.getParam("tol_dy", v)) opt.tol_dy = static_cast<float>(v);
  if (pnh.getParam("tol_dz", v)) opt.tol_dz = static_cast<float>(v);
  if (pnh.getParam("advance_dy", v)) opt.advance_dy = static_cast<float>(v);
  pnh.param<bool>("verbose", opt.verbose, opt.verbose);

  ros::Subscriber odom_sub = nh.subscribe("/mavros/local_position/odom", 10, odomCb);
  ros::Subscriber cloud_sub = nh.subscribe(cloud_topic, 1, cloudCb);

  ros::Subscriber done_sub;
  if (wait_for_avoidance) {
    done_sub = nh.subscribe(done_topic, 1, doneCb);
  } else {
    ROS_WARN("ring_node: wait_for_avoidance=false，直接按顺序执行（只用于单测穿环）");
  }

  // 视觉段接管后本节点要停手，否则两边抢 /mavros/setpoint_raw/local
  ros::Subscriber takeover_sub = nh.subscribe(vision_takeover_topic, 1, visionTakeoverCb);

  ros::Publisher setpoint_pub =
      nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);
  ros::Publisher handover_pub = nh.advertise<std_msgs::Bool>(handover_topic, 1, true);
  ros::Publisher ring_done_pub = nh.advertise<std_msgs::Bool>(ring_done_topic, 1, true);

  ros::Rate rate(10);

  // ---------------- 1) 等位姿和点云就绪 ----------------
  ROS_INFO("ring_node: 等待位姿与点云（cloud_topic = %s）", cloud_topic.c_str());
  int wait_cnt = 0;
  while (ros::ok() && (!have_pose || !have_cloud)) {
    ros::spinOnce();
    rate.sleep();
    if (++wait_cnt % 50 == 0) {
      ROS_WARN("ring_node: 还在等 %s%s",
               have_pose ? "" : "/mavros/local_position/odom ",
               have_cloud ? "" : cloud_topic.c_str());
    }
  }
  ROS_INFO("ring_node: 位姿与点云就绪（点云 %zu 点）", latest_cloud.size());

  // ---------------- 2) 等避障到达交换点 ----------------
  if (wait_for_avoidance) {
    ROS_INFO("ring_node: 等待避障完成信号 %s", done_topic.c_str());
    int t = 0;
    while (ros::ok() && !avoidance_done) {
      ros::spinOnce();
      rate.sleep();
      if (++t % 50 == 0) ROS_INFO("ring_node: 等待避障完成…（%.0f s）", t * 0.1);
    }
    ROS_INFO("ring_node: 避障已完成，开始交接");
  }

  // ---------------- 3) 交接控制权 ----------------
  // 顺序很关键：先让避障节点停止发布，再自己接管，否则两边同时往
  // /mavros/setpoint_raw/local 发指令，飞机会抖。
  std_msgs::Bool handover_msg;
  handover_msg.data = true;
  handover_pub.publish(handover_msg);
  ROS_INFO("ring_node: 已发 %s=true，等待 %.2f s 让避障节点退出",
           handover_topic.c_str(), handover_delay);

  const int delay_iters = static_cast<int>(handover_delay * 10.0);
  for (int i = 0; i < delay_iters && ros::ok(); ++i) {
    ros::spinOnce();
    rate.sleep();
  }

  // ---------------- 4) 穿环 ----------------
  opt.takeoff_z = static_cast<float>(std::isnan(takeoff_z) ? init_position_z_take_off : takeoff_z);
  ROS_INFO("ring_node: 开始穿环，takeoff_z = %.3f m，目标环心高度 = %.3f m",
           opt.takeoff_z, opt.takeoff_z + opt.altitude_rel);

  const bool ok = ring_task::run(latest_cloud, ring_pose, current_yaw, setpoint_pub, opt);

  std_msgs::Bool ring_done_msg;
  ring_done_msg.data = ok;
  ring_done_pub.publish(ring_done_msg);
  ROS_INFO("ring_node: 穿环流程结束（%s），进入悬停等待视觉", ok ? "已处理" : "未处理");

  // ---------------- 5) 悬停，等视觉节点接手 ----------------
  // 视觉没接管前必须一直发设定点（退出就没人发，PX4 ~1 s 后掉出 OFFBOARD）；
  // 收到 /mission/vision_takeover 后立刻停手退出，把控制权完全让给视觉段。
  geometry_msgs::Point hold = ring_pose.pose.position;
  int hover_cnt = 0;
  while (ros::ok()) {
    if (vision_takeover) {
      ROS_INFO("ring_node: 控制权已交给视觉段，本节点退出（不再发设定点）");
      break;
    }
    publishHold(setpoint_pub, hold, 0.0);
    ros::spinOnce();
    rate.sleep();
    if (++hover_cnt % 100 == 0) {
      ROS_INFO("ring_node: 悬停在 (%.2f, %.2f, %.2f)，等待视觉节点接手",
               hold.x, hold.y, hold.z);
    }
  }

  return 0;
}
