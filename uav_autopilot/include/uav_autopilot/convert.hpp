#ifndef UAV_AUTOPILOT__CONVERT_HPP_
#define UAV_AUTOPILOT__CONVERT_HPP_

#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "uav_core/types.hpp"
#include "uav_interfaces/msg/autopilot_state.hpp"
#include "uav_interfaces/msg/setpoint.hpp"

/*
    ROS 消息和 uav_core 里的结构互相换算
*/
namespace uav_autopilot
{
using uav_core::Vec3;

inline double to_seconds(const builtin_interfaces::msg::Time& t)
{
    return rclcpp::Time(t).seconds();
}

inline builtin_interfaces::msg::Time to_stamp(double seconds)
{
    return rclcpp::Time(static_cast<int64_t>(std::llround(std::max(0.0, seconds) * 1e9)));
}

template <typename T>
inline Vec3 to_vec(const T& m)
{
    return Vec3(m.x, m.y, m.z);
}

template <typename T>
inline void from_vec(const Vec3& v, T& m)
{
    m.x = v.x();
    m.y = v.y();
    m.z = v.z();
}

// Odometry 的速度按规定在机体系里，算法里用的是 map 系
inline uav_core::Odom to_odom(const nav_msgs::msg::Odometry& m)
{
    uav_core::Odom s;
    s.stamp = to_seconds(m.header.stamp);
    s.p = to_vec(m.pose.pose.position);
    const auto& q = m.pose.pose.orientation;
    s.q = uav_core::Quat(q.w, q.x, q.y, q.z);
    s.q = s.q.norm() > 1e-6 ? s.q.normalized() : uav_core::Quat::Identity();
    s.v = s.q * to_vec(m.twist.twist.linear);
    s.w = to_vec(m.twist.twist.angular);
    return s;
}

inline nav_msgs::msg::Odometry from_odom(const uav_core::Odom& s, const std::string& frame, const std::string& child)
{
    nav_msgs::msg::Odometry m;
    m.header.stamp = to_stamp(s.stamp);
    m.header.frame_id = frame;
    m.child_frame_id = child;
    from_vec(s.p, m.pose.pose.position);
    m.pose.pose.orientation.w = s.q.w();
    m.pose.pose.orientation.x = s.q.x();
    m.pose.pose.orientation.y = s.q.y();
    m.pose.pose.orientation.z = s.q.z();
    from_vec(s.q.conjugate() * s.v, m.twist.twist.linear);
    from_vec(s.w, m.twist.twist.angular);
    return m;
}

inline uav_core::Setpoint to_setpoint(const uav_interfaces::msg::Setpoint& m)
{
    uav_core::Setpoint s;
    s.stamp = to_seconds(m.header.stamp);
    s.arm = m.arm;
    s.kill = m.kill;
    s.p = to_vec(m.position);
    s.v = to_vec(m.velocity);
    s.a = to_vec(m.acceleration);
    s.yaw = m.yaw;
    s.yaw_rate = m.yaw_rate;
    return s;
}

inline uav_interfaces::msg::Setpoint from_setpoint(const uav_core::Setpoint& s)
{
    uav_interfaces::msg::Setpoint m;
    m.header.stamp = to_stamp(s.stamp);
    m.header.frame_id = "map";
    m.arm = s.arm;
    m.kill = s.kill;
    from_vec(s.p, m.position);
    from_vec(s.v, m.velocity);
    from_vec(s.a, m.acceleration);
    m.yaw = s.yaw;
    m.yaw_rate = s.yaw_rate;
    return m;
}

inline uav_core::AutopilotState to_autopilot(const uav_interfaces::msg::AutopilotState& m)
{
    uav_core::AutopilotState s;
    s.stamp = to_seconds(m.header.stamp);
    s.ready = m.ready;
    s.armed = m.armed;
    s.offboard = m.offboard;
    s.landed = m.landed;
    s.battery = m.battery;
    s.message = m.message;
    return s;
}

inline uav_interfaces::msg::AutopilotState from_autopilot(const uav_core::AutopilotState& s)
{
    uav_interfaces::msg::AutopilotState m;
    m.header.stamp = to_stamp(s.stamp);
    m.ready = s.ready;
    m.armed = s.armed;
    m.offboard = s.offboard;
    m.landed = s.landed;
    m.battery = static_cast<float>(s.battery);
    m.message = s.message;
    return m;
}
} // namespace uav_autopilot

#endif // UAV_AUTOPILOT__CONVERT_HPP_
