#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <sys/select.h>
#include <unistd.h>

#include <ros/ros.h>
#include <ros/master.h>

#include <mavros_msgs/State.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <boost/bind/bind.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include "orbit_panel/detect.hpp"

namespace {

constexpr double R = 1.5;
constexpr double H = 0.8;
constexpr double LAPS = 20.0;
constexpr double V = 1.8;
constexpr double ACC = 2.0;
constexpr double LEAD = 0.4;

std::mutex g_log_mutex;
const char* g_log_path = "panel.log";

double nowMono() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void logLine(const std::string& text) {
    std::time_t t = std::time(nullptr);
    std::tm tm_now{};
    localtime_r(&t, &tm_now);
    char ts[16];
    std::strftime(ts, sizeof(ts), "%H:%M:%S", &tm_now);
    std::ostringstream oss;
    oss << "[" << ts << "] " << text;
    const std::string line = oss.str();
    std::lock_guard<std::mutex> lock(g_log_mutex);
    std::cout << line << std::endl;
    std::ofstream out(g_log_path, std::ios::app);
    if (out) out << line << '\n';
}

template <typename... Args>
void logMsg(Args&&... args) {
    std::ostringstream oss;
    bool first = true;
    auto add = [&](const auto& value) {
        if (!first) oss << ' ';
        first = false;
        oss << value;
    };
    (add(args), ...);
    logLine(oss.str());
}

std::string fmtVec2(const Eigen::Vector2d& v, int prec = 3) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << "[" << v.x() << ", " << v.y() << "]";
    return oss.str();
}

std::string fmtVec3(const Eigen::Vector3d& v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
    return oss.str();
}

std::string joinComma(const std::vector<std::string>& items) {
    std::ostringstream oss;
    for (size_t i = 0; i < items.size(); ++i) {
        if (i) oss << ',';
        oss << items[i];
    }
    return oss.str();
}

bool contains(const std::vector<std::string>& items, const std::string& needle) {
    return std::find(items.begin(), items.end(), needle) != items.end();
}

double deltaAngle(double a, double b) {
    return std::atan2(std::sin(a - b), std::cos(a - b));
}

double median10(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    return 0.5 * (values[4] + values[5]);
}

std::string currentDateTime() {
    std::time_t t = std::time(nullptr);
    std::tm tm_now{};
    localtime_r(&t, &tm_now);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_now);
    return std::string(buf);
}

}  // namespace

class OrbitPanel {
public:
    OrbitPanel() : nh_() {}

    void run(bool flight) {
        bool sim_time = false;
        if (ros::param::get("/use_sim_time", sim_time) && sim_time) {
            logLine("Simulation detected");
            ros::shutdown();
            return;
        }
        std::vector<ros::master::TopicInfo> pub_topics;
        ros::master::getTopics(pub_topics);
        for (const auto& info : pub_topics) {
            if (info.name.rfind("/gazebo/", 0) == 0) {
                logLine("Simulation detected");
                ros::shutdown();
                return;
            }
        }

        auto sub_fcu = nh_.subscribe<mavros_msgs::State>("/mavros/state", 1, &OrbitPanel::fcuCb, this);
        auto sub_land = nh_.subscribe<mavros_msgs::ExtendedState>("/mavros/extended_state", 1, &OrbitPanel::landCb, this);
        auto sub_imu = nh_.subscribe<sensor_msgs::Imu>("/mavros/imu/data", 1, &OrbitPanel::imuCb, this);
        auto sub_lio = nh_.subscribe<nav_msgs::Odometry>("/Odometry", 1, &OrbitPanel::lioCb, this);
        auto sub_vision = nh_.subscribe<geometry_msgs::PoseStamped>("/mavros/vision_pose/pose", 1, &OrbitPanel::visionCb, this);
        auto sub_odom = nh_.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 1, &OrbitPanel::odomCb, this);

        message_filters::Subscriber<sensor_msgs::LaserScan> scan_filter(nh_, "/scan", 20);
        message_filters::Subscriber<nav_msgs::Odometry> odom_filter(nh_, "/mavros/local_position/odom", 20);
        using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::LaserScan, nav_msgs::Odometry>;
        message_filters::Synchronizer<SyncPolicy> sync(SyncPolicy(20), scan_filter, odom_filter);
        sync.registerCallback(boost::bind(&OrbitPanel::radarCb, this,
                                          boost::placeholders::_1, boost::placeholders::_2));

        bool entered = false;
        ros::Publisher pub;
        std::string stage = "GROUND";
        std::optional<Eigen::Vector2d> center;
        double progress = 0.0;
        double last = nowMono();
        double display = 0.0;
        double arm_try = 0.0;

        Eigen::Vector3d target = Eigen::Vector3d::Zero();
        Eigen::Vector3d origin = Eigen::Vector3d::Zero();

        double start = 0.0;
        double lift = 0.0;
        double stopped = 0.0;
        double request = 0.0;
        std::optional<double> settled;
        double prev = 0.0;
        double phase = 0.0;
        double speed = 0.0;
        double moving = 0.0;
        double mark = 0.0;
        std::string pending_input;

        logMsg(std::string(20, '='), "START", currentDateTime(),
               std::string("flight=") + (flight ? "True" : "False"));
        logMsg(flight ? "FLIGHT / RC authorization required" : "CHECK ONLY");

        while (ros::ok()) {
            ros::spinOnce();
            double now = nowMono();
            double dt = now - last;
            last = now;

            Inspection ins = inspect(now);
            std::string key = readKey(pending_input);
            std::string hint;

            if (stage == "GROUND") {
                bool ground = ins.bad.empty() && ins.s && !ins.s->armed &&
                              ins.land && ins.land->landed_state == 1 &&
                              ins.s->mode == "POSCTL" && dt < 0.15;
                if (!ground) {
                    hint = "Need disarmed POSCTL, ground";
                } else {
                    if (ins.c) {
                        if (!center || (*ins.c - *center).norm() > 0.05) {
                            center = *ins.c;
                            logMsg("Radar center locked:", fmtVec2(*center));
                        }
                    }
                    if (flight) {
                        hint = "READY 1 + Enter / RC authorization then automatic ascent";
                        if (key == "1") {
                            if (otherSetpointPublisher()) {
                                logLine("Other publisher");
                                return;
                            }
                            pub = nh_.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 1);
                            target = *ins.p;
                            origin = *ins.p;
                            start = nowMono();
                            stage = "STREAM";
                            hint.clear();
                            logMsg("STREAM started, radar center:",
                                   center ? fmtVec2(*center) : std::string("None"));
                            std::this_thread::sleep_for(std::chrono::milliseconds(25));
                            continue;
                        }
                    }
                }
            }

            if (stage != "GROUND") {
                std::optional<Eigen::Vector3d> fvel;
                std::optional<Eigen::Vector3d> facc;

                if (!ins.p || contains(ins.bad, "FCU") || contains(ins.bad, "LINK")) {
                    logLine("State lost / RC takeover");
                    return;
                }
                if (stage == "LAND" && ins.s->mode == "AUTO.LAND") {
                    logLine("PX4 AUTO.LAND confirmed. Monitor touchdown and disarm.");
                    return;
                }
                if (stage != "STREAM" && ins.s->mode != "OFFBOARD") {
                    logLine("Mode change / controller ended");
                    return;
                }
                if ((stage == "STREAM" || stage == "ASCEND" || stage == "HOVER") && ins.c) {
                    if (!center || (*ins.c - *center).norm() > 0.05) {
                        center = *ins.c;
                        logMsg("Radar center locked:", fmtVec2(*center));
                    }
                }
                Eigen::Vector2d xy = Eigen::Vector2d::Zero();
                double angle = 0.0;
                if (center) {
                    xy = ins.p->head<2>() - *center;
                    angle = std::atan2(xy.y(), xy.x());
                }
                std::string reason = joinComma(ins.bad);
                if (key == "0") reason = "operator";
                else if (dt > 0.15) reason = "loop delay";

                if (stage == "STREAM") {
                    if (ins.s->mode == "OFFBOARD") entered = true;
                    else if (ins.s->mode != "POSCTL" || entered) {
                        logLine("Mode change / cancelled");
                        return;
                    }
                    if (now - start > 15 || !ins.land || ins.land->landed_state != 1) {
                        reason = "ground timeout";
                    }
                    if (!reason.empty()) {
                        logMsg("Cancelled, take over:", reason);
                        return;
                    }
                    if (now - start >= 2) hint = "RC OFFBOARD starts ascent";
                    if (ins.s->mode == "OFFBOARD") {
                        stage = "ASCEND";
                        lift = now;
                        settled.reset();
                        hint.clear();
                        logLine("OFFBOARD detected -> ASCEND, arming");
                        arm_try = now;
                        requestArm();
                    }
                }

                if ((stage == "ASCEND" || stage == "HOVER") && ins.s && !ins.s->armed && now - arm_try > 2) {
                    arm_try = now;
                    requestArm();
                }

                if (stage == "ASCEND" && reason.empty()) {
                    target.z() = origin.z() + std::min(H, 0.18 * (now - lift));
                    if (now - lift > 12) {
                        reason = "ascent timeout";
                    } else if (ins.land && ins.land->landed_state == 2 &&
                               now - lift >= H / 0.18 &&
                               std::abs(ins.p->z() - origin.z() - H) < 0.08) {
                        if (!settled) {
                            settled = now;
                        } else if (now - *settled >= 1) {
                            if (!center) {
                                stage = "HOVER";
                                hint = "NO PILLAR CENTER: hover, 0=HOLD / RC takeover";
                                logLine("ASCEND done but no radar center -> HOVER");
                            } else {
                                stage = "ORBIT";
                                prev = phase = angle;
                                speed = 0.0;
                                moving = now;
                                mark = 0.0;
                                logMsg("ORBIT start, center:", fmtVec2(*center));
                            }
                        }
                    } else {
                        settled.reset();
                    }
                }

                if ((stage == "ORBIT" || stage == "SETTLE") && reason.empty()) {
                    if (!ins.land || ins.land->landed_state != 2 ||
                        std::abs(ins.p->z() - origin.z() - H) > 0.18) {
                        reason = "altitude";
                    }
                }

                if (stage == "ORBIT" && reason.empty()) {
                    double step = deltaAngle(angle, prev);
                    if (now - moving > 6) {
                        reason = "stalled";
                    } else {
                        progress += step;
                        prev = angle;
                        if (progress - mark > 0.1) {
                            moving = now;
                            mark = progress;
                        }
                        speed = std::min(V, speed + ACC * dt);
                        double dphase = std::min(speed * dt / R,
                                                 std::max(0.0, LEAD - deltaAngle(phase, angle)));
                        phase += dphase;
                        target = Eigen::Vector3d(center->x() + R * std::cos(phase),
                                                 center->y() + R * std::sin(phase),
                                                 origin.z() + H);
                        double ve = dt > 0 ? std::min(speed, dphase / dt * R) : 0.0;
                        fvel = Eigen::Vector3d(-ve * std::sin(phase),
                                               ve * std::cos(phase), 0.0);
                        facc = Eigen::Vector3d(-ve * ve / R * std::cos(phase),
                                               -ve * ve / R * std::sin(phase), 0.0);
                        if (progress >= LAPS * 2.0 * M_PI) {
                            stage = "SETTLE";
                            stopped = now;
                            settled.reset();
                            target = origin;
                            target.z() += H;
                            fvel.reset();
                            facc.reset();
                            logLine("ORBIT done -> SETTLE");
                        }
                    }
                }

                if (stage == "SETTLE" && reason.empty()) {
                    if (now - stopped > 8) {
                        reason = "landing position not stable";
                    } else if (!settled) {
                        settled = now;
                    } else if (now - *settled > 2) {
                        stage = "LAND";
                        request = now;
                        requestLand();
                    }
                }

                if (stage == "LAND" && now - request > 3) {
                    reason = "LAND not confirmed";
                }

                if (stage == "HOVER" && reason.empty()) {
                    target = Eigen::Vector3d(origin.x(), origin.y(), origin.z() + H);
                    if (center) {
                        Eigen::Vector2d hover_xy = ins.p->head<2>() - *center;
                        angle = std::atan2(hover_xy.y(), hover_xy.x());
                        stage = "ORBIT";
                        prev = phase = angle;
                        speed = 0.0;
                        moving = now;
                        mark = 0.0;
                        logMsg("ORBIT start from HOVER, center:", fmtVec2(*center));
                    } else {
                        hint = "NO PILLAR CENTER: hover, 0=HOLD / RC takeover";
                    }
                }

                if (!reason.empty() && stage != "HOLD") {
                    logMsg("HOLD / take over:", reason);
                    stage = "HOLD";
                    target = *ins.p;
                    fvel.reset();
                    facc.reset();
                }

                sendPoint(pub, target, fvel, facc);
            }

            if (now >= display) {
                display = now + 0.5;
                std::string tag = ins.bad.empty() ? "streams present" : ("WAIT " + joinComma(ins.bad));
                std::string radar_state = center ? "LOCK" : (ins.c ? "HAS_C" : "NONE");
                std::ostringstream st;
                st << stage << ' ' << (ins.s ? ins.s->mode : "-")
                   << " armed=" << ((ins.s && ins.s->armed) ? 1 : 0)
                   << " land=" << (ins.land ? std::to_string(ins.land->landed_state) : "-")
                   << ' ' << tag
                   << " radar=" << radar_state
                   << " laps=" << std::fixed << std::setprecision(3)
                   << (progress / (2.0 * M_PI))
                   << " p=" << (ins.p ? fmtVec3(*ins.p, 2) : std::string("None"));
                if (!hint.empty()) st << ' ' << hint;
                logLine(st.str());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
    }

private:
    struct Watch {
        bool has = false;
        double recv = 0.0;
        double stamp = 0.0;
    };

    struct TopicSpec {
        std::string key;
        std::string topic;
        double limit;
    };

    struct CenterSample {
        double stamp;
        Eigen::Vector2d center;
    };

    struct Inspection {
        std::vector<std::string> bad;
        const mavros_msgs::State* s = nullptr;
        const mavros_msgs::ExtendedState* land = nullptr;
        std::optional<Eigen::Vector3d> p;
        std::optional<Eigen::Vector2d> c;
    };

    ros::NodeHandle nh_;
    std::vector<TopicSpec> specs_{
        {"FCU", "/mavros/state", 2.0},
        {"LAND", "/mavros/extended_state", 2.0},
        {"IMU", "/mavros/imu/data", 0.35},
        {"LIO", "/Odometry", 0.35},
        {"VISION", "/mavros/vision_pose/pose", 0.35},
        {"ODOM", "/mavros/local_position/odom", 0.2},
    };
    Watch watch_[6];

    bool has_fcu_ = false;
    bool has_land_ = false;
    mavros_msgs::State state_;
    mavros_msgs::ExtendedState ext_;
    nav_msgs::Odometry odom_;
    std::deque<CenterSample> centers_;

    void setWatch(int i, double stamp) {
        watch_[i].has = true;
        watch_[i].stamp = stamp;
        watch_[i].recv = nowMono();
    }

    void fcuCb(const mavros_msgs::State::ConstPtr& msg) {
        state_ = *msg;
        has_fcu_ = true;
        setWatch(0, msg->header.stamp.toSec());
    }

    void landCb(const mavros_msgs::ExtendedState::ConstPtr& msg) {
        ext_ = *msg;
        has_land_ = true;
        setWatch(1, msg->header.stamp.toSec());
    }

    void imuCb(const sensor_msgs::Imu::ConstPtr& msg) {
        setWatch(2, msg->header.stamp.toSec());
    }

    void lioCb(const nav_msgs::Odometry::ConstPtr& msg) {
        setWatch(3, msg->header.stamp.toSec());
    }

    void visionCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        setWatch(4, msg->header.stamp.toSec());
    }

    void odomCb(const nav_msgs::Odometry::ConstPtr& msg) {
        odom_ = *msg;
        setWatch(5, msg->header.stamp.toSec());
    }

    void radarCb(const sensor_msgs::LaserScan::ConstPtr& scan,
                 const nav_msgs::Odometry::ConstPtr& od) {
        std::string frame = scan->header.frame_id;
        size_t first = frame.find_first_not_of('/');
        frame = (first == std::string::npos) ? std::string() : frame.substr(first);
        if (frame != "body" || od->header.frame_id != "map") return;
        const auto& pose = od->pose.pose;
        try {
            Eigen::Matrix3d rot = rotationFromQuaternion(pose.orientation);
            auto c = detectPillar(scan->ranges, scan->angle_min, scan->angle_increment,
                                  scan->range_min, scan->range_max, rot, 0.6);
            if (c) {
                Eigen::Vector2d center = *c + Eigen::Vector2d(pose.position.x, pose.position.y);
                if (center.allFinite()) {
                    centers_.push_back({scan->header.stamp.toSec(), center});
                    while (centers_.size() > 10) centers_.pop_front();
                }
            }
        } catch (const std::exception&) {
            return;
        }
    }

    Inspection inspect(double now) {
        Inspection out;
        out.s = has_fcu_ ? &state_ : nullptr;
        out.land = has_land_ ? &ext_ : nullptr;
        double t = ros::Time::now().toSec();
        for (size_t i = 0; i < specs_.size(); ++i) {
            const auto& sp = specs_[i];
            const auto& w = watch_[i];
            if (!w.has || now - w.recv > sp.limit ||
                !((t - w.stamp) >= -0.1 && (t - w.stamp) <= sp.limit)) {
                out.bad.push_back(sp.key);
            }
        }
        if (out.s && !out.s->connected) out.bad.push_back("LINK");

        if (!contains(out.bad, "ODOM")) {
            const auto& a = odom_.pose.pose.position;
            Eigen::Vector3d p(a.x, a.y, a.z);
            if (odom_.header.frame_id != "map" || !p.allFinite()) {
                out.bad.push_back("POSE");
            } else {
                out.p = p;
            }
        }

        if (centers_.size() == 10) {
            double last_stamp = centers_.back().stamp;
            double first_stamp = centers_.front().stamp;
            if (t - last_stamp >= -0.1 && t - last_stamp < 0.35 &&
                t - first_stamp < 2.0) {
                std::vector<double> xs, ys;
                xs.reserve(10);
                ys.reserve(10);
                for (const auto& s : centers_) {
                    xs.push_back(s.center.x());
                    ys.push_back(s.center.y());
                }
                Eigen::Vector2d mid(median10(xs), median10(ys));
                double max_dev = 0.0;
                for (const auto& s : centers_) {
                    max_dev = std::max(max_dev, (s.center - mid).norm());
                }
                if (max_dev < 0.12) out.c = mid;
            }
        }
        return out;
    }

    bool otherSetpointPublisher() {
        std::vector<ros::master::TopicInfo> topics;
        ros::master::getTopics(topics);
        for (const auto& info : topics) {
            const std::string& n = info.name;
            if (n.rfind("/mavros/setpoint", 0) != 0) continue;
            if (n.rfind("/mavros/setpoint_raw/target_", 0) == 0) continue;
            if (n.rfind("/mavros/setpoint_trajectory/", 0) == 0) continue;
            return true;
        }
        return false;
    }

    void sendPoint(const ros::Publisher& pub,
                   const Eigen::Vector3d& p,
                   const std::optional<Eigen::Vector3d>& vel,
                   const std::optional<Eigen::Vector3d>& acc) {
        if (!pub) return;
        mavros_msgs::PositionTarget msg;
        msg.header.stamp = ros::Time::now();
        msg.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
        int mask = 1024 + 2048;
        if (!vel) mask += 8 + 16 + 32;
        if (!acc) mask += 64 + 128 + 256;
        msg.type_mask = static_cast<unsigned short>(mask);
        msg.position.x = p.x();
        msg.position.y = p.y();
        msg.position.z = p.z();
        if (vel) {
            msg.velocity.x = vel->x();
            msg.velocity.y = vel->y();
            msg.velocity.z = vel->z();
        }
        if (acc) {
            msg.acceleration_or_force.x = acc->x();
            msg.acceleration_or_force.y = acc->y();
            msg.acceleration_or_force.z = acc->z();
        }
        pub.publish(msg);
    }

    void requestArm() {
        ros::ServiceClient client = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
        std::thread([client]() mutable {
            try {
                if (!client.waitForExistence(ros::Duration(0.5))) {
                    logLine("Arming request failed: service unavailable");
                    return;
                }
                mavros_msgs::CommandBool srv;
                srv.request.value = true;
                if (client.call(srv)) {
                    logLine(std::string("Arming requested: ") +
                            (srv.response.success ? "True" : "False") + " " +
                            std::to_string(srv.response.result));
                } else {
                    logLine("Arming request failed");
                }
            } catch (const std::exception& e) {
                logLine(std::string("Arming request failed: ") + e.what());
            }
        }).detach();
    }

    void requestLand() {
        ros::ServiceClient client = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
        std::thread([client]() mutable {
            try {
                if (!client.waitForExistence(ros::Duration(0.5))) {
                    logLine("Landing request failed: service unavailable");
                    return;
                }
                mavros_msgs::SetMode srv;
                srv.request.base_mode = 0;
                srv.request.custom_mode = "AUTO.LAND";
                if (client.call(srv)) {
                    if (!srv.response.mode_sent) logLine("Landing rejected / take over");
                } else {
                    logLine("Landing request failed");
                }
            } catch (const std::exception& e) {
                logLine(std::string("Landing request failed: ") + e.what());
            }
        }).detach();
    }

    std::string readKey(std::string& pending) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(STDIN_FILENO, &fds);
        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 0;
        int ready = select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv);
        if (ready > 0) {
            char buf[128];
            ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
            if (n > 0) pending.append(buf, static_cast<size_t>(n));
        }
        size_t pos = pending.find('\n');
        if (pos == std::string::npos) return "";
        std::string line = pending.substr(0, pos);
        pending.erase(0, pos + 1);
        size_t first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) return "";
        size_t last = line.find_last_not_of(" \t\r\n");
        return line.substr(first, last - first + 1);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "orbit_real_panel", ros::init_options::AnonymousName);
    bool flight = argc > 1 && std::string(argv[1]) == "flight";
    OrbitPanel panel;
    panel.run(flight);
    return 0;
}
