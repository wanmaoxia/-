#pragma once

#include <optional>
#include <vector>

#include <Eigen/Core>
#include <geometry_msgs/Quaternion.h>

Eigen::Matrix3d rotationFromQuaternion(const geometry_msgs::Quaternion& q);

std::optional<Eigen::Vector2d> squareCenter(const std::vector<Eigen::Vector2d>& pts, double side);

std::optional<Eigen::Vector2d> detectPillar(const std::vector<float>& ranges,
                                             double angle_min,
                                             double angle_increment,
                                             double range_min,
                                             double range_max,
                                             const Eigen::Matrix3d& rot,
                                             double side);
