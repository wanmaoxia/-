#include "orbit_panel/detect.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Eigenvalues>

Eigen::Matrix3d rotationFromQuaternion(const geometry_msgs::Quaternion& q) {
    Eigen::Vector4d a(q.x, q.y, q.z, q.w);
    double n = a.norm();
    if (!(n > 0.98 && n < 1.02)) {
        throw std::invalid_argument("bad orientation");
    }
    double x = a[0] / n;
    double y = a[1] / n;
    double z = a[2] / n;
    double w = a[3] / n;
    Eigen::Matrix3d R;
    R << 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
         2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
         2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y);
    return R;
}

std::optional<Eigen::Vector2d> squareCenter(const std::vector<Eigen::Vector2d>& pts, double side) {
    if (pts.size() < 2) return std::nullopt;
    Eigen::Vector2d chord = pts.back() - pts.front();
    double span = chord.norm();
    if (!(span > 0.87 * side && span < 1.53 * side)) return std::nullopt;

    Eigen::Vector2d normal(-chord.y(), chord.x());
    normal /= span;
    size_t k = 0;
    double max_gap = -1.0;
    for (size_t i = 0; i < pts.size(); ++i) {
        double gap = std::abs((pts[i] - pts.front()).dot(normal));
        if (gap > max_gap) {
            max_gap = gap;
            k = i;
        }
    }

    std::vector<Eigen::Vector2d> edge = pts;
    if (max_gap > 0.055) {
        std::vector<Eigen::Vector2d> first(pts.begin(), pts.begin() + static_cast<long>(k) + 1);
        std::vector<Eigen::Vector2d> second(pts.begin() + static_cast<long>(k), pts.end());
        double span1 = (first.back() - first.front()).norm();
        double span2 = (second.back() - second.front()).norm();
        edge = (span2 > span1) ? second : first;
    }
    if (edge.size() < 6) return std::nullopt;

    Eigen::Vector2d mid = Eigen::Vector2d::Zero();
    for (const auto& p : edge) mid += p;
    mid /= static_cast<double>(edge.size());

    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    for (const auto& p : edge) {
        Eigen::Vector2d d = p - mid;
        cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);
    if (solver.info() != Eigen::Success) return std::nullopt;
    Eigen::Vector2d axis = solver.eigenvectors().col(1);
    double axis_norm = axis.norm();
    if (!(axis_norm > 0.0) || !std::isfinite(axis_norm)) return std::nullopt;
    axis /= axis_norm;
    normal = Eigen::Vector2d(-axis.y(), axis.x());
    if (normal.dot(mid) < 0.0) normal = -normal;

    double along_min = std::numeric_limits<double>::infinity();
    double along_max = -std::numeric_limits<double>::infinity();
    double side_mean = 0.0;
    for (const auto& p : edge) {
        double along = (p - mid).dot(axis);
        along_min = std::min(along_min, along);
        along_max = std::max(along_max, along);
        side_mean += (p - mid).dot(normal);
    }
    side_mean /= static_cast<double>(edge.size());
    double ptp = along_max - along_min;
    if (!(ptp > 0.84 * side && ptp < 1.08 * side)) return std::nullopt;

    double var = 0.0;
    for (const auto& p : edge) {
        double v = (p - mid).dot(normal) - side_mean;
        var += v * v;
    }
    double sd = std::sqrt(var / static_cast<double>(edge.size()));
    if (sd > 0.022) return std::nullopt;

    Eigen::Vector2d center = mid + axis * ((along_min + along_max) / 2.0) + normal * (side / 2.0);

    double sumsq = 0.0;
    double maxabs = 0.0;
    for (const auto& p : pts) {
        Eigen::Vector2d d = p - center;
        double lx = std::abs(d.dot(axis));
        double ly = std::abs(d.dot(normal));
        double err = std::max(lx, ly) - side / 2.0;
        sumsq += err * err;
        maxabs = std::max(maxabs, std::abs(err));
    }
    double rms = std::sqrt(sumsq / static_cast<double>(pts.size()));
    if (rms < 0.025 && maxabs < 0.065) return center;
    return std::nullopt;
}

std::optional<Eigen::Vector2d> detectPillar(const std::vector<float>& ranges,
                                            double angle_min,
                                            double angle_increment,
                                            double range_min,
                                            double range_max,
                                            const Eigen::Matrix3d& rot,
                                            double side) {
    std::vector<Eigen::Vector2d> xy;
    xy.reserve(ranges.size());
    const Eigen::Matrix2d R = rot.topLeftCorner<2, 2>();
    for (size_t i = 0; i < ranges.size(); ++i) {
        double d = ranges[i];
        if (!std::isfinite(d) || d < range_min || d > range_max) continue;
        double theta = angle_min + static_cast<double>(i) * angle_increment;
        Eigen::Vector2d body(d * std::cos(theta), d * std::sin(theta));
        xy.push_back(R * body);
    }
    if (xy.size() < 5) return std::nullopt;

    std::vector<std::vector<Eigen::Vector2d>> groups(1);
    groups[0].push_back(xy[0]);
    for (size_t i = 1; i < xy.size(); ++i) {
        if ((xy[i] - xy[i - 1]).norm() > 0.13) groups.emplace_back();
        groups.back().push_back(xy[i]);
    }
    if (groups.size() > 1 && (xy.front() - xy.back()).norm() < 0.13) {
        std::vector<Eigen::Vector2d> last = groups.back();
        groups.pop_back();
        groups[0].insert(groups[0].begin(), last.begin(), last.end());
    }

    std::vector<Eigen::Vector2d> hits;
    for (const auto& pts : groups) {
        if (pts.size() < 6) continue;
        auto c = squareCenter(pts, side);
        if (c) hits.push_back(*c);
    }
    if (hits.size() == 1) return hits[0];
    return std::nullopt;
}
