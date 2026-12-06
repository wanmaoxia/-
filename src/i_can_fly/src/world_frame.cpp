// 点云世界系转换节点
// 订阅 /livox/points（雷达/机体系点云）和 /mavros/local_position/pose（飞机在世界系下的位姿），
// 对每颗点做刚体变换：p_world = R * (p_body + lidar_offset) + t，发布到 /livox/points_world。
// 之后下游处理（裁剪、聚类、避障）都基于世界系坐标，且点云随飞机移动可正确累积建图。
//
// 【注意】/mavros/local_position/pose 的原点是「起飞点」，不是 Gazebo 世界原点。
// 因此需要 offset_x/y/z 把坐标搬回世界系：
//     t = pose + (offset_x, offset_y, offset_z)
// 本任务起飞点是 (-9.5, -4, 0)，所以 offset 默认取 -9.5 / -4.0。

#include <Eigen/Geometry>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <cmath>

ros::Publisher pub_world;

// 最新一次收到的飞机位姿（以起飞点为原点的局部系）
geometry_msgs::PoseStamped latest_pose;
bool pose_ready = false;
bool use_odometry = false;
ros::Time last_pose_time;

// 起飞点在世界系中的坐标（把局部系搬回世界系）
double offset_x = 0.0;
double offset_y = 0.0;
double offset_z = 0.0;

// 雷达相对机体中心的高度偏移 [m]
double lidar_z = 0.0;

void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  latest_pose = *msg;
  pose_ready = true;
  last_pose_time = ros::Time::now();
}

void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  latest_pose.header = msg->header;
  latest_pose.pose = msg->pose.pose;
  pose_ready = true;
  last_pose_time = ros::Time::now();
}

void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  // 位姿还没来过（比如飞控还没连接），没法变换，直接丢帧并提醒。
  if (!pose_ready) {
    ROS_WARN_THROTTLE(2.0, "还没收到 /mavros/local_position/pose，暂时无法转换到世界系");
    return;
  }

  // 位姿太旧也提醒一下（超过 1 秒说明位姿流断了）。
  const auto now = ros::Time::now();
  if ((now - last_pose_time).toSec() > 1.0) {
    ROS_WARN_THROTTLE(2.0, "位姿超过 1 秒没更新，跳过这一帧点云");
    return;
  }

  // ---- 构造变换：位置 t + 姿态 R -------------------------------------
  const auto& p = latest_pose.pose.position;
  const auto& q = latest_pose.pose.orientation;

  // 【修改点 1】平移量加上起飞点偏移，把局部系搬回世界系
  Eigen::Vector3f t(p.x + offset_x, p.y + offset_y, p.z + offset_z);

  // 注意：四元数如果是全零（仿真还没给姿态），当单位阵处理，避免 NaN。
  Eigen::Quaternionf rot(q.w, q.x, q.y, q.z);
  if (q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z == 0.0) {
    rot = Eigen::Quaternionf::Identity();
  }
  rot.normalize();
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.translation() = t;
  transform.linear() = rot.toRotationMatrix();
  // ---------------------------------------------------------------------

  // 读入点云，逐点变换
  pcl::PointCloud<pcl::PointXYZI>::Ptr frame(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::fromROSMsg(*msg, *frame);

  pcl::PointCloud<pcl::PointXYZI> world_cloud;
  world_cloud.reserve(frame->size());
  for (const auto& point : frame->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;  // 跳过无效点
    }

    // 【修改点 2】先把点从雷达原点挪到机体质心高度，再做刚体变换
    Eigen::Vector3f p_body(point.x, point.y, point.z + static_cast<float>(lidar_z));
    Eigen::Vector3f pw = transform * p_body;

    pcl::PointXYZI out;
    out.x = pw.x();
    out.y = pw.y();
    out.z = pw.z();
    out.intensity = point.intensity;
    world_cloud.push_back(out);
  }
  world_cloud.width = static_cast<std::uint32_t>(world_cloud.size());
  world_cloud.height = 1;
  world_cloud.is_dense = false;

  // 发布到世界系话题
  sensor_msgs::PointCloud2 out_msg;
  pcl::toROSMsg(world_cloud, out_msg);
  out_msg.header = msg->header;
  out_msg.header.frame_id = use_odometry ? latest_pose.header.frame_id : "world";
  pub_world.publish(out_msg);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "world_frame_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");  // 【修改点 3】新增私有命名空间，用来读参数

  // 读取参数：起飞点世界坐标 + 雷达高度
  pnh.param<double>("offset_x", offset_x, 0.0);
  pnh.param<double>("offset_y", offset_y, 0.0);
  pnh.param<double>("offset_z", offset_z, 0.0);
  pnh.param<double>("lidar_z", lidar_z, 0.0);
  pnh.param("use_odometry", use_odometry, false);

  ROS_INFO("world_frame_node: offset=(%.2f, %.2f, %.2f), lidar_z=%.2f",
           offset_x, offset_y, offset_z, lidar_z);

  pub_world = nh.advertise<sensor_msgs::PointCloud2>("/livox/points_world", 1, true);

  ros::Subscriber pose_sub;
  if (use_odometry) {
    pose_sub = nh.subscribe("/mavros/local_position/odom", 10, odomCallback);
  } else {
    pose_sub = nh.subscribe("/mavros/local_position/pose", 10, poseCallback);
  }
  auto cloud_sub = nh.subscribe<sensor_msgs::PointCloud2>(
      "/livox/points", 1, cloudCallback);

  ROS_INFO("world_frame_node: /livox/points (机体系) -> /livox/points_world (世界系)");
  ros::spin();
  return 0;
}
