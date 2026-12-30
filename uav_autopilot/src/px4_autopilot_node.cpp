#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "px4_msgs/msg/battery_status.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_attitude.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "uav_autopilot/convert.hpp"
#include "uav_autopilot/px4_frames.hpp"

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleStatus;
using uav_core::Vec3;

/*
    接 PX4，用它的 offboard 模式，仿真和真机一样。接口和 gz_autopilot_node 完全一样
    ---autopilot/setpoint 换成 PX4 的 TrajectorySetpoint，PX4 的位置、姿态换成 odom
    ---PX4 的位置从它自己开机的地方算起，要对到 map 上，三种办法：
       map_origin 给了 map 原点的经纬度、海拔，直接对，最准，室外用 RTK 时用它
       external_position 室内用视觉、动捕定位，给 PX4 的位置本来就是 map 里的，不用对
       都没有时，按飞机一开始停在 start_position 校准，第一次解锁以后不再动
    ---人用遥控器切出 offboard 以后，这里不会再抢回来
*/
class Px4AutopilotNode: public rclcpp::Node
{
public:
    Px4AutopilotNode(): Node("px4_autopilot_node")
    {
        name = this->declare_parameter("name", std::string("uav1"));
        const std::string ns = this->declare_parameter("px4_namespace", std::string("/uav1"));
        system_id = static_cast<int>(this->declare_parameter("system_id", 1));
        const auto start = this->declare_parameter("start_position", std::vector<double>{0.0, 0.0, 0.0});
        start_position = Vec3(start.at(0), start.at(1), start.at(2));
        frames = uav_autopilot::Px4Frames(this->declare_parameter("map_yaw", 0.0));
        const auto geo = this->declare_parameter("map_origin", std::vector<double>());
        has_origin = geo.size() == 3;
        if (has_origin)
        {
            origin = {geo[0], geo[1], geo[2]};
        }
        external = this->declare_parameter("external_position", false);
        start_tolerance = this->declare_parameter("start_tolerance", 1.0);

        const auto fast = rclcpp::SensorDataQoS().keep_last(1);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", fast);
        state_pub_ = this->create_publisher<uav_interfaces::msg::AutopilotState>("autopilot/state", fast);
        mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            in<px4_msgs::msg::OffboardControlMode>(ns, "offboard_control_mode"), 5);
        target_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            in<px4_msgs::msg::TrajectorySetpoint>(ns, "trajectory_setpoint"), 5);
        command_pub_ = this->create_publisher<VehicleCommand>(in<VehicleCommand>(ns, "vehicle_command"), 5);

        setpoint_sub_ = this->create_subscription<uav_interfaces::msg::Setpoint>(
            "autopilot/setpoint", fast,
            [this](const uav_interfaces::msg::Setpoint::ConstSharedPtr msg) { on_setpoint(*msg); });
        position_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
            out<px4_msgs::msg::VehicleLocalPosition>(ns, "vehicle_local_position"), fast,
            [this](const px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) { on_position(*msg); });
        attitude_sub_ = this->create_subscription<px4_msgs::msg::VehicleAttitude>(
            out<px4_msgs::msg::VehicleAttitude>(ns, "vehicle_attitude"), fast,
            [this](const px4_msgs::msg::VehicleAttitude::ConstSharedPtr msg)
            {
                before = last;
                last.stamp = sample_time(msg->timestamp_sample);
                last.q = frames.attitude_to_map(uav_core::Quat(msg->q[0], msg->q[1], msg->q[2], msg->q[3]));
            });
        status_sub_ = this->create_subscription<VehicleStatus>(out<VehicleStatus>(ns, "vehicle_status"), fast,
                                                               [this](const VehicleStatus::ConstSharedPtr msg)
                                                               { on_status(*msg); });
        land_sub_ = this->create_subscription<px4_msgs::msg::VehicleLandDetected>(
            out<px4_msgs::msg::VehicleLandDetected>(ns, "vehicle_land_detected"), fast,
            [this](const px4_msgs::msg::VehicleLandDetected::ConstSharedPtr msg)
            { landed = msg->landed || msg->maybe_landed; });
        battery_sub_ = this->create_subscription<px4_msgs::msg::BatteryStatus>(
            out<px4_msgs::msg::BatteryStatus>(ns, "battery_status"), fast,
            [this](const px4_msgs::msg::BatteryStatus::ConstSharedPtr msg) { battery = msg->remaining; });
        timer_ = rclcpp::create_timer(this, this->get_clock(), 50ms, std::bind(&Px4AutopilotNode::on_timer, this));
        RCLCPP_INFO(this->get_logger(), "%s waits for PX4 on %s/fmu.", name.c_str(), ns.c_str());
    }

private:
    // PX4 的话题带版本号：版本大于 0 时，名字后面加 _v 和版本
    template <typename T>
    static auto version(int) -> decltype(T::MESSAGE_VERSION, uint32_t())
    {
        return T::MESSAGE_VERSION;
    }

    template <typename T>
    static uint32_t version(long)
    {
        return 0;
    }

    template <typename T>
    static std::string topic(const std::string& ns, const std::string& side, const std::string& n)
    {
        const uint32_t v = version<T>(0);
        return ns + "/fmu/" + side + "/" + n + (v > 0 ? "_v" + std::to_string(v) : "");
    }

    template <typename T>
    static std::string in(const std::string& ns, const std::string& n)
    {
        return topic<T>(ns, "in", n);
    }

    template <typename T>
    static std::string out(const std::string& ns, const std::string& n)
    {
        return topic<T>(ns, "out", n);
    }

    // 认标识时图像和定位要按同一个时间对齐，所以用 PX4 的采样时间，不用收到的时间
    // 仿真里 PX4 用的就是仿真时间，真机上 Agent 会和电脑对时。对不上就退回收到的时间
    double sample_time(uint64_t microseconds)
    {
        const double now = this->now().seconds(), t = 1e-6 * static_cast<double>(microseconds);
        if (std::abs(now - t) < 0.3)
        {
            return t;
        }
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 30000,
                             "%s: PX4 time is %.2f s off, using the time of arrival.", name.c_str(), now - t);
        return now;
    }

    // 姿态和位置是分开发的，差最多 20 ms，按转得多快推到同一时刻
    uav_core::Quat attitude_at(double t) const
    {
        const double dt = last.stamp - before.stamp;
        if (dt < 0.004 || dt > 0.1)
        {
            return last.q;
        }
        return before.q.slerp(uav_core::clamp((t - before.stamp) / dt, 0.0, 2.5), last.q).normalized();
    }

    void on_position(const px4_msgs::msg::VehicleLocalPosition& m)
    {
        valid = m.xy_valid && m.z_valid && m.v_xy_valid && m.v_z_valid;
        if (!valid || last.stamp < 0.0)
        {
            return;
        }
        if (m.xy_global)
        {
            frames.set_latitude(m.ref_lat);
        }
        const double stamp = sample_time(m.timestamp_sample), dt = uav_core::clamp(stamp - position_time, 0.0, 0.1);
        position_time = stamp;
        const Vec3 local = frames.to_map(Vec3(m.x, m.y, m.z));
        // EKF 重置时位置会跳一下，偏移跟着改，外面看到的不跳
        if (has_position && (m.xy_reset_counter != xy_resets || m.z_reset_counter != z_resets) && ever_armed)
        {
            const Vec3 jump = frames.to_map(Vec3(m.xy_reset_counter != xy_resets ? m.delta_xy[0] : 0.0F,
                                                 m.xy_reset_counter != xy_resets ? m.delta_xy[1] : 0.0F,
                                                 m.z_reset_counter != z_resets ? m.delta_z : 0.0F));
            offset -= jump;
            RCLCPP_WARN(this->get_logger(), "%s: the position estimate was reset by %.2f m.", name.c_str(),
                        jump.norm());
        }
        xy_resets = m.xy_reset_counter;
        z_resets = m.z_reset_counter;
        if (external || (has_origin && m.xy_global && m.z_global))
        {
            const Vec3 want = external ? Vec3(Vec3::Zero())
                                       : frames.enu_to_map(uav_autopilot::Px4Frames::enu_between(
                                             origin, {m.ref_lat, m.ref_lon, m.ref_alt}));
            // 飞着的时候一点一点改过去，外面看到的位置不会跳
            offset = armed ? Vec3(offset + uav_core::limit_norm(want - offset, 0.3 * dt)) : want;
        }
        else if (!ever_armed)
        {
            const Vec3 now_offset = start_position - local;
            offset = has_position && (now_offset - offset).norm() < 1.0 ? Vec3(offset + 0.02 * (now_offset - offset))
                                                                        : now_offset;
        }
        has_position = true;

        uav_core::Odom s;
        s.stamp = stamp;
        s.p = local + offset;
        s.v = frames.to_map(Vec3(m.vx, m.vy, m.vz));
        s.q = attitude_at(s.stamp);
        start_error = ever_armed ? 0.0 : (s.p - start_position).norm();
        odom_pub_->publish(uav_autopilot::from_odom(s, "map", name + "/base_link"));
    }

    void on_status(const VehicleStatus& m)
    {
        const bool was = offboard;
        armed = m.arming_state == VehicleStatus::ARMING_STATE_ARMED;
        offboard = m.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        checks_pass = m.pre_flight_checks_pass;
        ever_armed = ever_armed || armed;
        if (armed && was && !offboard)
        {
            taken_over = true;
            RCLCPP_WARN(this->get_logger(), "%s left offboard mode, nav_state %d. Not taking it back.", name.c_str(),
                        m.nav_state);
        }
        if (!armed)
        {
            taken_over = false;
        }
        status_time = this->now();
        has_status = true;
    }

    void on_setpoint(const uav_interfaces::msg::Setpoint& msg)
    {
        const auto s = uav_autopilot::to_setpoint(msg);
        want_arm = s.arm;
        setpoint_time = this->now();
        ++setpoint_count;
        if (s.kill)
        {
            send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F, 21196.0F); // 强制上锁
            return;
        }
        px4_msgs::msg::OffboardControlMode mode; // timestamp 填 0，由 PX4 按收到的时间算
        mode.position = s.p.allFinite() || std::isfinite(s.p.x()) || std::isfinite(s.p.z());
        mode.velocity = !mode.position;
        mode_pub_->publish(mode);

        px4_msgs::msg::TrajectorySetpoint t;
        const Vec3 p = frames.to_ned(s.p - offset), v = frames.to_ned(s.v), a = frames.to_ned(s.a);
        for (int k = 0; k < 3; ++k)
        {
            t.position[k] = static_cast<float>(p[k]);
            t.velocity[k] = static_cast<float>(v[k]);
            t.acceleration[k] = static_cast<float>(a[k]);
            t.jerk[k] = std::numeric_limits<float>::quiet_NaN();
        }
        t.yaw = std::isfinite(s.yaw) ? static_cast<float>(frames.yaw_to_ned(s.yaw))
                                     : std::numeric_limits<float>::quiet_NaN();
        t.yawspeed =
            std::isfinite(s.yaw_rate) ? static_cast<float>(-s.yaw_rate) : std::numeric_limits<float>::quiet_NaN();
        target_pub_->publish(t);
    }

    void on_timer()
    {
        const rclcpp::Time now = this->now();
        const bool linked = has_status && (now - status_time).seconds() < 2.0;
        uav_interfaces::msg::AutopilotState s;
        s.header.stamp = now;
        s.armed = armed;
        s.offboard = armed && offboard;
        s.landed = landed || !armed;
        s.battery = battery;
        // 还没有飞过：报告的位置应该就在起点，差得多说明定位还没有稳，或者 map_origin、map_yaw 填错了
        const bool in_place = start_tolerance <= 0.0 || start_error < start_tolerance;
        // PX4 的飞行前检查看的是它现在的模式。刚开机是悬停模式，要有卫星定位，室内永远通不过；offboard 不要
        // 所以室内先不看，起飞时切进 offboard 再看，那时候没有通过，PX4 自己也不肯解锁
        const bool checked = checks_pass || armed || (external && !offboard);
        s.ready = linked && valid && has_position && in_place && checked;
        s.message = !linked      ? "没有收到 PX4 的消息"
                    : !valid     ? "PX4 还没有定位"
                    : taken_over ? "已经被人接管"
                    : !in_place  ? "PX4 报告的位置和起点差 " + std::to_string(start_error).substr(0, 4) + " m"
                    : !checked   ? "PX4 的飞行前检查没有通过，原因看它的终端或者 QGroundControl"
                                 : "";
        if (linked)
        {
            state_pub_->publish(s);
        }

        if (setpoint_count == 0 || (now - setpoint_time).seconds() > 0.5)
        {
            return;
        }
        if (last_request.nanoseconds() > 0 && (now - last_request).seconds() < 0.6)
        {
            return;
        }
        // 先连续发一阵目标，PX4 才肯进 offboard；进去以后再解锁
        if (want_arm && !armed && s.ready && setpoint_count > 40)
        {
            last_request = now;
            if (!offboard)
            {
                send(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
            }
            else
            {
                send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);
            }
        }
        else if (!want_arm && armed && landed && !taken_over)
        {
            last_request = now;
            send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F);
        }
    }

    void send(uint32_t command, float param1, float param2 = 0.0F)
    {
        VehicleCommand c;
        c.command = command;
        c.param1 = param1;
        c.param2 = param2;
        c.target_system = static_cast<uint8_t>(system_id);
        c.target_component = 1;
        c.source_system = static_cast<uint8_t>(system_id);
        c.source_component = 1;
        c.from_external = true;
        command_pub_->publish(c);
    }

    std::string name;
    int system_id = 1;
    uav_autopilot::Px4Frames frames;
    Vec3 start_position = Vec3::Zero();
    uav_autopilot::GeoPoint origin;
    bool has_origin = false;
    bool external = false;
    double start_tolerance = 1.0;
    double start_error = 0.0;
    Vec3 offset = Vec3::Zero(); // PX4 的坐标加上它，就是 map 里的
    double position_time = 0.0;
    struct Attitude
    {
        double stamp = -1.0;
        uav_core::Quat q = uav_core::Quat::Identity();
    };
    Attitude last, before; // 最近两次的姿态
    bool has_position = false;
    bool has_status = false;
    bool valid = false;
    bool checks_pass = false;
    bool armed = false;
    bool offboard = false;
    bool landed = true;
    bool ever_armed = false;
    bool taken_over = false;
    bool want_arm = false;
    float battery = 1.0F;
    int setpoint_count = 0;
    uint8_t xy_resets = 0;
    uint8_t z_resets = 0;
    rclcpp::Time status_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time setpoint_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_request{0, 0, RCL_ROS_TIME};
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<uav_interfaces::msg::AutopilotState>::SharedPtr state_pub_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr target_pub_;
    rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
    rclcpp::Subscription<uav_interfaces::msg::Setpoint>::SharedPtr setpoint_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;
    rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
    rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Px4AutopilotNode>());
    rclcpp::shutdown();
    return 0;
}
