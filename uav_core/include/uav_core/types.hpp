#ifndef UAV_CORE__TYPES_HPP_
#define UAV_CORE__TYPES_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

/*
    公用的类型和小函数。坐标系都是东北天：x 朝东，y 朝北，z 朝上；机体系 x 朝前，y 朝左，z 朝上
    ---和 PX4 的北东地、前右下之间的换算只在 px4_autopilot_node 里做
*/
namespace uav_core
{
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;

inline double nan_value()
{
    return std::numeric_limits<double>::quiet_NaN();
}

inline Vec3 nan_vec()
{
    return Vec3::Constant(nan_value());
}

inline double clamp(double v, double lo, double hi)
{
    return std::min(hi, std::max(lo, v));
}

inline double wrap_angle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

inline double yaw_of(const Quat& q)
{
    return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

inline Quat quat_from_yaw(double yaw)
{
    return Quat(Eigen::AngleAxisd(yaw, Vec3::UnitZ()));
}

// 绕竖直轴转 yaw
inline Vec3 rotate_yaw(double yaw, const Vec3& v)
{
    const double c = std::cos(yaw), s = std::sin(yaw);
    return Vec3(c * v.x() - s * v.y(), s * v.x() + c * v.y(), v.z());
}

inline Vec3 limit_norm(const Vec3& v, double max_norm)
{
    const double n = v.norm();
    return n > max_norm && n > 1e-9 ? Vec3(v * (max_norm / n)) : v;
}

// 水平和竖直分开限制
inline Vec3 limit_velocity(const Vec3& v, double max_xy, double max_up, double max_down)
{
    Vec3 out = v;
    const double n = std::hypot(v.x(), v.y());
    if (n > max_xy && n > 1e-9)
    {
        out.x() *= max_xy / n;
        out.y() *= max_xy / n;
    }
    out.z() = clamp(v.z(), -max_down, max_up);
    return out;
}

// 0 到 1 之间平滑过渡，两头速度、加速度都是 0
inline double smooth_step(double x)
{
    x = clamp(x, 0.0, 1.0);
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
}

inline double smooth_step_rate(double x)
{
    if (x <= 0.0 || x >= 1.0)
    {
        return 0.0;
    }
    return 30.0 * x * x * (1.0 - x) * (1.0 - x);
}

// 一架无人机的位置、速度、姿态、角速度（机体系）
struct Odom
{
    double stamp = -1.0;
    Vec3 p = Vec3::Zero();
    Vec3 v = Vec3::Zero();
    Quat q = Quat::Identity();
    Vec3 w = Vec3::Zero();

    double yaw() const
    {
        return yaw_of(q);
    }
};

// 给飞控的目标，不用的项是 NaN。arm 为 false 表示落地以后上锁
struct Setpoint
{
    double stamp = -1.0;
    bool arm = false;
    bool kill = false;
    Vec3 p = nan_vec();
    Vec3 v = nan_vec();
    Vec3 a = nan_vec();
    double yaw = nan_value();
    double yaw_rate = nan_value();
};

// 飞控的状态
struct AutopilotState
{
    double stamp = -1.0;
    bool ready = false;
    bool armed = false;
    bool offboard = false;
    bool landed = true;
    double battery = 1.0;
    std::string message; // 没准备好的原因
};
} // namespace uav_core

#endif // UAV_CORE__TYPES_HPP_
