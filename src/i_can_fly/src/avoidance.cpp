// avoidance.cpp  ——  第五关避障节点（单文件版）
//
// 分工（第五关是多节点协作）：
//   点云节点 pcl_node：/cloud_registered → 累计/裁剪/降采样/去噪/聚类
//                      → 发布 /pipeline_denoised（世界系 ENU 的干净点云）
//   本节点：订阅 /pipeline_denoised，取出"最近的一个障碍点"，跑人工势场，
//          发 /mavros/setpoint_raw/local；飞到交换点后无限悬停，等穿环节点接手。
//
// 与第三关的区别：
//   1) 删掉了 360 个 bin 的方位角离散化（bin_range / cal_min_distance），
//      改为直接对去噪点云做"高度切片 + 最近点"，并用"数据关联"代替 bin 迟滞：
//      记住上一帧选中的那个障碍点的位置，下一帧优先沿用离它最近的点。
//   2) 不再自己处理原始点云（fromROSMsg 只做一次，交给 pcl 节点滤波）。
//   3) 到达后不降落，无限悬停。
//
// 保留的第三关经验：固定绕行侧、切向分量、侧向偏置、避障开关迟滞、
// 障碍过身退出、外圈刹车限制、禁止倒车。

#include <clocale>
#include <cmath>
#include <iostream>
#include <string>

#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

using std::cout;
using std::endl;

//--------------------------------------------常量--------------------------------------------------
#define NO_OBSTACLE  100.0f                                    //没有障碍时的哨兵距离 [m]
// 巡航高度 [m]，默认 0.8 = 实机验收高度。做成参数是为了单元测试时能"飞越柱阵"。
float g_altitude = 0.8f;

// 任务书 4.1 起飞得分点：悬停到 1.2 m 并保持 3 秒（30 分）
float takeoff_z         = 1.20f;
float takeoff_hover_sec = 3.0f;
bool  takeoff_hovering  = false;
ros::Time takeoff_hover_t0;

// 是否启用人工势场。false 时只做纯追踪（打点直线飞），用于单独测试后续环节。
bool avoid_enable = true;

//============================================ 一、template.h 内联部分 ============================================
mavros_msgs::PositionTarget setpoint_raw;                       //发给飞控的设定点

mavros_msgs::State current_state;
void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
	current_state = *msg;
}

nav_msgs::Odometry local_pos;                                   //最新里程计
double yaw = 0.0;                                               //当前航向 [rad]

float init_position_x_take_off = 0;                             //起飞点（平移原点）
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
bool  flag_init_position = false;

void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
	local_pos = *msg;

	// 四元数 -> yaw（等价于 tf::Matrix3x3(quat).getRPY 的第三个分量）
	const auto& q = msg->pose.pose.orientation;
	yaw = atan2(2.0 * (q.w * q.z + q.x * q.y),
	            1.0 - 2.0 * (q.y * q.y + q.z * q.z));

	// 首次收到 z != 0 时记录起飞点
	if (!flag_init_position && msg->pose.pose.position.z != 0.0)
	{
		init_position_x_take_off = msg->pose.pose.position.x;
		init_position_y_take_off = msg->pose.pose.position.y;
		init_position_z_take_off = msg->pose.pose.position.z;
		flag_init_position = true;
	}
}

// 起飞用：目标 = 偏移 + 起飞点；每轴误差和 yaw 都在容差内则返回 true
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max)
{
	setpoint_raw.type_mask = /*1+2+4*/ 8 + 16 + 32 + 64 + 128 + 256 + 512 /*+1024*/ + 2048;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = x + init_position_x_take_off;
	setpoint_raw.position.y = y + init_position_y_take_off;
	setpoint_raw.position.z = z + init_position_z_take_off;
	setpoint_raw.yaw = target_yaw;

	return (fabs(local_pos.pose.pose.position.x - x - init_position_x_take_off) < error_max &&
	        fabs(local_pos.pose.pose.position.y - y - init_position_y_take_off) < error_max &&
	        fabs(local_pos.pose.pose.position.z - z - init_position_z_take_off) < error_max &&
	        fabs(yaw - target_yaw) < 0.1);
}

//============================================ 二、感知：从点云里取一个"最近障碍点" ============================================
// 上位机（pcl_node）已经做完累计/裁剪/降采样/去噪，这里只做两件事：
//   1) 高度切片 + 距离带过滤
//   2) 取最近点，并用"数据关联"保持目标不跳（代替第三关的 bin 迟滞）
float z_band             = 0.15f;                               //高度切片厚度 [m]
float min_obstacle_range = 0.10f;                               //小于该距离的点丢弃（自机残留） [m]
float max_obstacle_range = 6.00f;                               //大于该距离的点丢弃 [m]

float distance_c = NO_OBSTACLE;                                 //最近障碍点距离 [m]（到柱面）
float angle_c    = 0.0f;                                        //最近障碍点的机体系方位角 [度]，0=机头

// 数据关联：记住上一帧选中的那个障碍点的世界坐标，下一帧优先沿用离它最近的点
bool  has_track  = false;
float tracked_x  = 0.0f;
float tracked_y  = 0.0f;
float sticky_hyst = 0.10f;                                      //沿用上一目标的距离容差 [m]

//============================================ 三、避障算法 ============================================
float R_outside, R_inside;                                      //安全半径 [m]
float p_R;                                                      //外圈比例参数
float p_r;                                                      //内圈比例参数
float p_tangent;                                                //切向比例（破解局部最优）
float distance_cx, distance_cy;                                 //最近障碍点相对机体的 XY（机体系）
float vel_collision[2];                                         //躲避障碍部分速度（机体系）
float vel_collision_ENU[2];                                     //躲避障碍部分世界速度
float vel_collision_max;                                        //躲避障碍部分速度限幅
float p_xy;                                                     //追踪部分位置环P
float vel_track[2];                                             //追踪部分速度
float vel_track_max;                                            //追踪部分速度限幅

// 策略常数
const int   kDetourSide = +1;                                   //固定绕行侧：+1 左, -1 右
int         detour_side = 0;
const float kTrackDecayDuringAvoid = 0.80f;                     //避障时追踪衰减（限幅之后生效）
const float kBrakeGainOuter         = 0.20f;                    //外圈保留的"刹车"比例
const float kMinForwardOuter        = 0.12f;                    //外圈保底前进 [m/s]
const float kMinForwardInner        = 0.03f;                    //内圈保底前进 [m/s]
const float kSideBias               = 0.05f;                    //恒定侧向偏置 [m/s]

// 安全距离：小于它时取消"保底前进"，允许停下甚至后退。
// 之前的实测里最小柱面距离只有 0.16 m（机身半径 0.2 m），就是被保底前进硬挤过去的。
const float kSafeDist               = 0.35f;

// 输出
std_msgs::Bool flag_collision_avoidance;                        //是否进入避障模式
float vel_sp_ENU[2];                                            //ENU 下的总速度
float vel_sp_max;                                               //总速度限幅

// 任务状态
int   mission_num = 0;
float if_debug    = 0;
float err_max     = 0.2f;

float target_x = 6.9f;                                          //交换点（本地系）
float target_y = -0.6f;                                         //偏右一点：避开两堵墙角（y=0 时离 door-ring 墙角只有 0.94 m，会被顶住）

// 柱阵在 x 方向的生成上界（odom）：世界 -3.4 + 9.5 = 6.10
// 越过 pillar_x_max + pillar_exit_tol 之后停止避障，直奔交接点。
float pillar_x_max    = 6.10f;
float pillar_exit_tol = 0.40f;

// 交接标志：穿环节点启动后会往 /mission/handover 发 true，
// 本节点收到后立刻停止发布设定点并退出，避免两个节点同时往
// /mavros/setpoint_raw/local 发指令、把飞机指令打乱。
std::string handover_topic = "/mission/handover";
bool        handover_requested = false;

void handover_cb(const std_msgs::Bool::ConstPtr& msg)
{
	if (msg->data) handover_requested = true;
}

//机体系向量 -> 世界系向量
void rotation_yaw(float yaw_angle, float input[2], float output[2])
{
	output[0] = input[0] * cos(yaw_angle) - input[1] * sin(yaw_angle);
	output[1] = input[0] * sin(yaw_angle) + input[1] * cos(yaw_angle);
}

//点云回调：只做"高度切片 + 取最近点 + 数据关联"
void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
	pcl::PointCloud<pcl::PointXYZ> cloud;
	pcl::fromROSMsg(*msg, cloud);
	if (cloud.points.empty())
	{
		has_track = false;
		distance_c = NO_OBSTACLE;
		return;
	}

	const float px = local_pos.pose.pose.position.x;
	const float py = local_pos.pose.pose.position.y;
	const float pz = local_pos.pose.pose.position.z;
	if (!isfinite(px) || !isfinite(py) || !isfinite(pz)) return;

	float best_r = NO_OBSTACLE, best_x = 0.0f, best_y = 0.0f;   //全局最近点
	float trk_r  = NO_OBSTACLE, trk_x  = 0.0f, trk_y  = 0.0f;   //离"上一目标"最近的点

	const int count = static_cast<int>(cloud.points.size());
	for (int i = 0; i < count; i++)
	{
		const float x = cloud.points[i].x;
		const float y = cloud.points[i].y;
		const float z = cloud.points[i].z;

		if (!isfinite(x) || !isfinite(y) || !isfinite(z)) continue;
		if (fabs(z - pz) > z_band) continue;                    //高度切片

		const float dx = x - px;
		const float dy = y - py;
		const float r  = sqrt(dx * dx + dy * dy);
		if (r < min_obstacle_range || r > max_obstacle_range) continue;

		if (r < best_r) { best_r = r; best_x = x; best_y = y; }

		//与上一帧目标做关联：只要在 0.6 m 内就算"同一个障碍物"
		if (has_track)
		{
			const float dtx = x - tracked_x;
			const float dty = y - tracked_y;
			if (dtx * dtx + dty * dty < 0.36f && r < trk_r)
			{
				trk_r = r; trk_x = x; trk_y = y;
			}
		}
	}

	//优先沿用上一帧的障碍物，除非它已经明显更远（sticky_hyst）
	if (has_track && trk_r < NO_OBSTACLE && trk_r <= best_r + sticky_hyst)
	{
		best_r = trk_r; best_x = trk_x; best_y = trk_y;
	}
	else if (best_r < NO_OBSTACLE)
	{
		tracked_x = best_x; tracked_y = best_y; has_track = true;
	}

	if (best_r >= NO_OBSTACLE)                                  //这一帧没有障碍
	{
		has_track  = false;
		distance_c = NO_OBSTACLE;
		angle_c    = 0.0f;
		return;
	}

	distance_c = best_r;

	//世界系方位角 - 机体偏航角 = 机体系角度（0 度 = 机头方向，逆时针为正）
	const float bearing_world = atan2(best_y - py, best_x - px) * 180.0 / M_PI;
	float bearing = bearing_world - yaw * 180.0 / M_PI;
	while (bearing < 0)    bearing += 360;
	while (bearing >= 360) bearing -= 360;
	angle_c = bearing;
}

//避障函数：由 distance_c / angle_c 生成速度指令
void collision_avoidance(float tx, float ty)
{
	const float a_wrap = (angle_c > 180.0f) ? (angle_c - 360.0f) : angle_c;
	const float abs_a  = fabs(a_wrap);

	//是否启用避障：进入 R_outside，退出 R_outside*1.2；
	//障碍物转到身后(>110°)且出了内圈也退出（继续避让只会被往回推）
	if (flag_collision_avoidance.data)
	{
		const bool passed = (abs_a > 110.0f) && (distance_c > R_inside);
		flag_collision_avoidance.data = (!passed) && (distance_c < R_outside * 1.2f);
	}
	else
	{
		flag_collision_avoidance.data = (distance_c < R_outside);
	}

	detour_side = flag_collision_avoidance.data ? kDetourSide : 0;

	// ★ 出了柱阵就不再避障
	// 柱子在 x 方向的生成范围（odom）：实测 [0.90, 6.10]
	//   meta.pillar_region = [[-8.6, -3.4], [-5.6, -0.4]] → 世界 x ≤ -3.4 → odom ≤ 6.10
	//   100 组布局逐组统计，最靠后的一根柱子在 odom x = 6.10
	// 所以越过 6.10 + 容差 之后，前方不可能再有柱子，
	// 直接打点去交接点——既不会被门墙/残留点顶住，也不会在终点附近绕圈。
	{
		const float x_now = local_pos.pose.pose.position.x;
		const float x_exit = pillar_x_max + pillar_exit_tol;
		if (x_now > x_exit)
		{
			if (flag_collision_avoidance.data)
			{
				ROS_INFO("已越过柱阵 x=%.2f (> %.2f)，停止避障，直奔交接点",
				         x_now, x_exit);
			}
			flag_collision_avoidance.data = false;
			detour_side = 0;
		}
	}

	// ★ 调试开关：关掉人工势场，只做纯追踪（打点直线飞）
	// 用来单独验证后面的穿环等环节，不受避障行为影响。
	if (!avoid_enable)
	{
		flag_collision_avoidance.data = false;
		detour_side = 0;
	}

	//追踪速度
	vel_track[0] = p_xy * (tx - local_pos.pose.pose.position.x);
	vel_track[1] = p_xy * (ty - local_pos.pose.pose.position.y);

	float vel_max = fmax(fabs(vel_track[0]), fabs(vel_track[1]));
	if (vel_max > vel_track_max && vel_max > 1e-6f)
	{
		vel_track[0] = vel_track[0] * vel_track_max / vel_max;
		vel_track[1] = vel_track[1] * vel_track_max / vel_max;
	}

	//★衰减必须放在限幅之后★，否则远距离时会被限幅吃掉
	if (flag_collision_avoidance.data)
	{
		vel_track[0] *= kTrackDecayDuringAvoid;
		vel_track[1] *= kTrackDecayDuringAvoid;
	}

	vel_collision[0] = 0;
	vel_collision[1] = 0;

	if (flag_collision_avoidance.data)
	{
		distance_cx = distance_c * cos(angle_c * M_PI / 180.0f);
		distance_cy = distance_c * sin(angle_c * M_PI / 180.0f);

		float F_c = 0;
		if (distance_c > R_inside)                 //外圈：温和推开
		{
			F_c = p_R * (R_outside - distance_c);
		}
		else                                       //内圈：强力顶开
		{
			F_c = p_R * (R_outside - R_inside) + p_r * (R_inside - distance_c);
		}

		const float ang = angle_c * M_PI / 180.0f;
		const float ux  = -cos(ang);               //径向：远离障碍
		const float uy  = -sin(ang);
		const float ttx =  uy;                     //切向：径向顺时针转 90°
		const float tty = -ux;

		if (distance_c > 0.01f)                    //避免 0/0
		{
			vel_collision[0] = F_c * (ux + p_tangent * detour_side * ttx);
			vel_collision[1] = F_c * (uy + p_tangent * detour_side * tty);
		}

		vel_collision[1] += detour_side * kSideBias;   //恒定侧向偏置，破除对称抖动

		float vel_max2 = fmax(fabs(vel_collision[0]), fabs(vel_collision[1]));
		if (vel_max2 > vel_collision_max && vel_max2 > 1e-6f)
		{
			for (int i = 0; i < 2; i++)
			{
				vel_collision[i] = vel_collision[i] * vel_collision_max / vel_max2;
			}
		}

		ROS_INFO_THROTTLE(1.0, "[avoid] d=%.2f a=%.0f side=%d F=%.2f vc=(%.2f, %.2f)",
		                  distance_c, angle_c, detour_side, F_c,
		                  vel_collision[0], vel_collision[1]);
	}

	//机体系 -> 世界系
	rotation_yaw(yaw, vel_collision, vel_collision_ENU);

	//目标方向单位向量
	float gx = tx - local_pos.pose.pose.position.x;
	float gy = ty - local_pos.pose.pose.position.y;
	const float gn = sqrt(gx * gx + gy * gy);
	if (gn > 1e-3f) { gx /= gn; gy /= gn; }
	else            { gx = 1.0f; gy = 0.0f; }

	//限制斥力"拖后腿"的纵向分量：外圈只保留 20% 刹车，内圈才完整刹车
	if (flag_collision_avoidance.data)
	{
		const float along = vel_collision_ENU[0] * gx + vel_collision_ENU[1] * gy;
		if (along < 0.0f)
		{
			const float brake_gain = (distance_c > R_inside) ? kBrakeGainOuter : 1.0f;
			vel_collision_ENU[0] -= (1.0f - brake_gain) * along * gx;
			vel_collision_ENU[1] -= (1.0f - brake_gain) * along * gy;
		}
	}

	vel_sp_ENU[0] = vel_track[0] + vel_collision_ENU[0];
	vel_sp_ENU[1] = vel_track[1] + vel_collision_ENU[1];

	//禁止倒车：沿目标方向不低于一个下限
	//★安全阀：贴柱太近时取消保底前进，允许停下甚至后退★
	{
		const float v_along = vel_sp_ENU[0] * gx + vel_sp_ENU[1] * gy;

		float v_along_min;
		if (distance_c < kSafeDist)
		{
			v_along_min = 0.0f;                                    // 贴太近：不再强行往前
		}
		else if (flag_collision_avoidance.data && distance_c < R_inside)
		{
			v_along_min = kMinForwardInner;
		}
		else
		{
			v_along_min = kMinForwardOuter;
		}

		if (v_along < v_along_min)
		{
			const float dv = v_along_min - v_along;
			vel_sp_ENU[0] += dv * gx;
			vel_sp_ENU[1] += dv * gy;
		}
	}

	//总速度限幅（等比例缩放保持方向）
	float vel_max3 = fmax(fabs(vel_sp_ENU[0]), fabs(vel_sp_ENU[1]));
	if (vel_max3 > vel_sp_max && vel_max3 > 1e-6f)
	{
		for (int i = 0; i < 2; i++)
		{
			vel_sp_ENU[i] = vel_sp_ENU[i] * vel_sp_max / vel_max3;
		}
	}

	ROS_INFO_THROTTLE(1.0, "[cmd] d=%.2f a=%.0f side=%d along=%.3f vsp=(%.2f, %.2f)",
	                  distance_c, angle_c, detour_side,
	                  vel_sp_ENU[0] * gx + vel_sp_ENU[1] * gy,
	                  vel_sp_ENU[0], vel_sp_ENU[1]);
}

//============================================ 四、打印 ============================================
void print_param()
{
	cout << "=== 避障参数 ===" << endl;
	cout << "巡航高度 altitude: " << g_altitude << "   err_max: " << err_max << "   if_debug: " << if_debug
	     << "   避障启用: " << (avoid_enable ? "是" : "否(纯追踪)") << endl;
	cout << "起飞悬停: " << takeoff_z << " m 保持 " << takeoff_hover_sec << " s（起飞得分点）" << endl;
	cout << "target(交换点): (" << target_x << ", " << target_y << ")"
	     << "   越过 x=" << (pillar_x_max + pillar_exit_tol) << " 后停止避障" << endl;
	cout << "R_outside: " << R_outside << "   R_inside: " << R_inside << endl;
	cout << "p_xy: " << p_xy << "   vel_track_max: " << vel_track_max << endl;
	cout << "p_R: " << p_R << "   p_r: " << p_r << "   p_tangent: " << p_tangent << endl;
	cout << "vel_collision_max: " << vel_collision_max << "   vel_sp_max: " << vel_sp_max << endl;
	cout << "z_band: " << z_band << "   obstacle_range: [" << min_obstacle_range
	     << ", " << max_obstacle_range << "]   sticky_hyst: " << sticky_hyst << endl;
	cout << "handover_topic: " << handover_topic << "   (到达后收到 true 就退出)" << endl;
	if (if_debug == 1) cout << "自动offboard" << endl;
	else               cout << "遥控器offboard" << endl;
}

//============================================ 五、主函数 ============================================
int main(int argc, char** argv)
{
	setlocale(LC_ALL, "");

	ros::init(argc, argv, "avoidance_node");
	ros::NodeHandle nh;
	ros::NodeHandle pnh("~");   // 私有命名空间：~confirm_start 等

	// ---- 订阅 ----
	ros::Subscriber state_sub     = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
	ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

	// 点云节点处理后的干净点云（世界系 ENU）
	std::string cloud_topic = "/pipeline_denoised";
	nh.param<std::string>("cloud_topic", cloud_topic, std::string("/pipeline_denoised"));
	ros::Subscriber cloud_sub = nh.subscribe<sensor_msgs::PointCloud2>(cloud_topic, 1, cloud_cb);
	ROS_INFO("订阅点云话题: %s", cloud_topic.c_str());

	ros::Publisher mavros_setpoint_pos_pub =
	    nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

	// 到达交换点时置 true（latch），穿环节点靠它判断"可以接手了"
	ros::Publisher avoidance_done_pub =
	    nh.advertise<std_msgs::Bool>("/mission/avoidance_done", 1, true);

	ros::ServiceClient arming_client   = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
	ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

	ros::Rate rate(20);

	// ---- 参数 ----
	nh.param<float>("target_x", target_x, 6.9f);
	nh.param<float>("target_y", target_y, -0.6f);
	nh.param<float>("altitude", g_altitude, 0.8f);
	nh.param<float>("takeoff_z", takeoff_z, 1.20f);
	nh.param<float>("takeoff_hover_sec", takeoff_hover_sec, 3.0f);
	nh.param<bool>("avoid_enable", avoid_enable, true);
	nh.param<float>("pillar_x_max", pillar_x_max, 6.10f);
	nh.param<float>("pillar_exit_tol", pillar_exit_tol, 0.40f);

	nh.param<float>("R_outside", R_outside, 1.6f);
	nh.param<float>("R_inside",  R_inside,  0.8f);

	nh.param<float>("p_xy", p_xy, 0.5f);
	nh.param<float>("vel_track_max", vel_track_max, 0.25f);

	nh.param<float>("p_R", p_R, 0.6f);
	nh.param<float>("p_r", p_r, 1.2f);
	nh.param<float>("p_tangent", p_tangent, 0.30f);

	nh.param<float>("vel_collision_max", vel_collision_max, 0.30f);
	nh.param<float>("vel_sp_max", vel_sp_max, 0.30f);

	nh.param<float>("z_band", z_band, 0.15f);
	nh.param<float>("min_obstacle_range", min_obstacle_range, 0.10f);
	nh.param<float>("max_obstacle_range", max_obstacle_range, 6.0f);
	nh.param<float>("sticky_hyst", sticky_hyst, 0.10f);

	nh.param<float>("if_debug", if_debug, 0.0f);
	nh.param<float>("err_max", err_max, 0.2f);
	nh.param<std::string>("handover_topic", handover_topic, std::string("/mission/handover"));

	print_param();

	// 交接订阅：留空字符串表示"不交接，一直悬停"
	ros::Subscriber handover_sub;
	if (!handover_topic.empty())
	{
		handover_sub = nh.subscribe(handover_topic, 1, handover_cb);
		ROS_INFO("交接话题: %s（收到 true 后停止发布并退出）", handover_topic.c_str());
	}
	else
	{
		ROS_INFO("交接话题未配置，到达交换点后将一直悬停");
	}

	// ---- 开始条件 ----
	// ---- 开始条件 ----
	// 手动调试时默认在终端敲 1 再开始。
	// 但被 roslaunch 拉起时 stdin 不是终端，cin 会立刻读到 EOF、choice 保持 0，
	// 节点就会"起来就 finished cleanly"。所以 launch 里必须传 confirm_start:=false。
	// 注意：launch 里写在 <node> 内部的参数是【私有】的（/avoidance_node/xxx），
	// 必须用私有句柄 pnh 读；用 nh 读会读不到、静默退回默认值。
	bool confirm_start = true;
	pnh.param<bool>("confirm_start", confirm_start, true);

	if (confirm_start)
	{
		int choice = 0;
		cout << "1 to go on , else to quit" << endl;
		std::cin >> choice;
		if (choice != 1) return 0;
	}
	else
	{
		ROS_INFO("confirm_start = false，跳过手动确认，直接开始");
	}

	ros::spinOnce();
	rate.sleep();

	while (ros::ok() && !current_state.connected)
	{
		ros::spinOnce();
		rate.sleep();
	}
	ROS_INFO("飞控已连接");

	mavros_msgs::SetMode offb_set_mode;
	offb_set_mode.request.custom_mode = "OFFBOARD";

	mavros_msgs::CommandBool arm_cmd;
	arm_cmd.request.value = true;

	ros::Time last_request = ros::Time::now();

	// ================= 阶段 1：起飞 =================
	while (ros::ok())
	{
		if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
		{
			if (if_debug == 1)
			{
				if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
				{
					ROS_INFO("Offboard enabled");
				}
			}
			else
			{
				ROS_INFO("Waiting for OFFBOARD mode");
			}
			last_request = ros::Time::now();
		}
		else if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
		{
			if (arming_client.call(arm_cmd) && arm_cmd.response.success)
			{
				ROS_INFO("Vehicle armed");
			}
			last_request = ros::Time::now();
		}

		// 任务书 4.1：稳定悬停到 1.2 m 并保持 3 秒（30 分）
		// 所以起飞段先爬 1.2 再计时，悬停够了才降回巡航高度去避障。
		if (fabs(local_pos.pose.pose.position.z - init_position_z_take_off - takeoff_z) < 0.20f)
		{
			if (!takeoff_hovering)
			{
				takeoff_hovering = true;
				takeoff_hover_t0 = ros::Time::now();
				ROS_INFO("已到 1.2 m，开始悬停 %.1f s（起飞得分点）", takeoff_hover_sec);
			}
			if ((ros::Time::now() - takeoff_hover_t0).toSec() >= takeoff_hover_sec)
			{
				mission_num = 1;
				last_request = ros::Time::now();
				break;
			}
		}
		else
		{
			takeoff_hovering = false;
		}

		mission_pos_cruise(0, 0, takeoff_z, 0, err_max);
		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();
	}

	// 悬停够了，降到避障巡航高度（实机 0.8 m）
	if (fabs(g_altitude - takeoff_z) > 0.05f)
	{
		ROS_INFO("起飞得分点完成，降到巡航高度 %.2f m", g_altitude);
		for (int i = 0; i < 100 && ros::ok(); i++)
		{
			mission_pos_cruise(0, 0, g_altitude, 0, err_max);
			mavros_setpoint_pos_pub.publish(setpoint_raw);
			ros::spinOnce();
			rate.sleep();
			if (fabs(local_pos.pose.pose.position.z - init_position_z_take_off - g_altitude) < 0.15f) break;
		}
	}
	ROS_INFO("起飞完成，进入避障；交换点 = (%.2f, %.2f)", target_x, target_y);

	// ================= 阶段 2：避障 =================
	int print_cnt = 0;
	while (ros::ok())
	{
		if (mission_num != 2)
		{
			mission_num = 2;
			ROS_INFO("mission_num = %d (avoidance)", mission_num);
		}

		collision_avoidance(target_x, target_y);

		// xy 速度 + z 位置 + 固定朝向
		setpoint_raw.type_mask = 1 + 2 + 32 + 64 + 128 + 256 + 512 + 2048;
		setpoint_raw.coordinate_frame = 1;
		// 高度基准统一：odom 的 z 零点不在水平面上（实测每次启动都可能不同），
		// 巡航高度必须写成"起飞点 + 相对高度"，不能用绝对的 g_altitude，
		// 否则会出现"从柱顶上飞过去"这种高度错位。
		setpoint_raw.position.z = init_position_z_take_off + g_altitude;
		setpoint_raw.velocity.x = vel_sp_ENU[0];
		setpoint_raw.velocity.y = vel_sp_ENU[1];
		setpoint_raw.yaw        = 0;

		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();

		if (++print_cnt % 20 == 0)   // 1 Hz
		{
			// obs = 最近障碍点的水平距离（100 表示这一帧没看到任何障碍点）
			// 排查用：obs 一直是 100 → 点云没进来；obs 掉到 0.2 还撞 → 参数/几何问题
			ROS_INFO("[pos] (%.2f, %.2f)  dist_to_target = %.2f  obs = %.2f m / %.0f deg  avoid=%d",
			         local_pos.pose.pose.position.x,
			         local_pos.pose.pose.position.y,
			         sqrt(pow(local_pos.pose.pose.position.x - target_x, 2) +
			              pow(local_pos.pose.pose.position.y - target_y, 2)),
			         distance_c, angle_c, flag_collision_avoidance.data ? 1 : 0);
		}

		// 到达交换点
		const float dx = local_pos.pose.pose.position.x - target_x;
		const float dy = local_pos.pose.pose.position.y - target_y;
		if (sqrt(dx * dx + dy * dy) < 0.3f)
		{
			mission_num = 3;
			ROS_INFO("mission_num = %d (arrived)", mission_num);

			// 通知穿环节点：避障已到交换点，可以接手
			std_msgs::Bool done_msg;
			done_msg.data = true;
			avoidance_done_pub.publish(done_msg);
			break;
		}
	}

	// ================= 阶段 3：到达交换点，无限悬停（交给穿环节点）=================
	// 用位置控制锁住此刻的位置：速度控制只能"保持零速度"，位置控制才是真悬停
	const double hx = local_pos.pose.pose.position.x;
	const double hy = local_pos.pose.pose.position.y;
	const double hz = local_pos.pose.pose.position.z;

	setpoint_raw.type_mask = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;   // 位置 + yaw
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x = hx;
	setpoint_raw.position.y = hy;
	setpoint_raw.position.z = hz;
	setpoint_raw.yaw        = 0;

	ROS_INFO("=== 到达交换点 (%.2f, %.2f, %.2f)，开始悬停，等待穿环节点接手 ===", hx, hy, hz);

	int hover_cnt = 0;
	while (ros::ok())
	{
		// 穿环节点已经接手：立刻停止发布，把控制权让出去
		if (handover_requested)
		{
			ROS_INFO("=== 收到交接请求，停止发布设定点，退出避障节点 ===");
			break;
		}

		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();

		if (++hover_cnt % 100 == 0)   // 每 5 s 报一次
		{
			ROS_INFO("[hover] 保持 (%.2f, %.2f, %.2f) 已 %.0f s，等待接手",
			         hx, hy, hz, hover_cnt * 0.05);
		}
	}

	ROS_INFO("avoidance node finished");
	return 0;
}
