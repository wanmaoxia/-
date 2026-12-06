#include <livox_ros_driver2/CustomMsg.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

int main(int argc, char** argv)
{
    ros::init(argc, argv, "livox_to_pointcloud2");
    ros::NodeHandle nh;

    auto publisher = nh.advertise<sensor_msgs::PointCloud2>("/livox/points", 1);

    const auto subscriber = nh.subscribe<livox_ros_driver2::CustomMsg>(
        "/livox/lidar", 1,
        [&](const livox_ros_driver2::CustomMsg::ConstPtr& input) {
            sensor_msgs::PointCloud2 cloud;
            cloud.header = input->header;
            cloud.height = 1;
            cloud.is_dense = false;

            sensor_msgs::PointCloud2Modifier modifier(cloud);
            modifier.setPointCloud2Fields(
                4,
                "x", 1, sensor_msgs::PointField::FLOAT32,
                "y", 1, sensor_msgs::PointField::FLOAT32,
                "z", 1, sensor_msgs::PointField::FLOAT32,
                "intensity", 1, sensor_msgs::PointField::FLOAT32);
            modifier.resize(input->points.size());


            if (!input->points.empty()) {
                // 上面定义的四个 float 字段按顺序连续存放。
                sensor_msgs::PointCloud2Iterator<float> point(cloud, "x");
                for (const auto& input_point : input->points) {
                    point[0] = input_point.x;
                    point[1] = input_point.y;
                    point[2] = input_point.z;
                    point[3] = static_cast<float>(input_point.reflectivity);
                    ++point;
                }
            }

            publisher.publish(cloud);
        });

    ros::spin();
    return 0;
}//转换点云消息类型，虚拟机里面的点云是一个新的消息类型
