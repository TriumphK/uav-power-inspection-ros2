#ifndef UAV_AUTOPILOT__PX4_FRAMES_HPP_
#define UAV_AUTOPILOT__PX4_FRAMES_HPP_

#include "uav_core/types.hpp"

/*
    PX4 的北东地、前右下，和这里的 map、前左上互相换算
    ---map_yaw：map 的 x 轴从正东逆时针转了多少。仿真里是 0，真的线路按走向填
*/
namespace uav_autopilot
{
using uav_core::Mat3;
using uav_core::Quat;
using uav_core::Vec3;

class Px4Frames
{
public:
    explicit Px4Frames(double map_yaw = 0.0): turn(map_yaw)
    {
    }

    Vec3 to_map(const Vec3& ned) const
    {
        return uav_core::rotate_yaw(-turn, Vec3(ned.y(), ned.x(), -ned.z()));
    }

    // 有的分量可能是 NaN：水平两个一起换，竖直单独换
    Vec3 to_ned(const Vec3& map) const
    {
        const Vec3 flat = uav_core::rotate_yaw(turn, Vec3(map.x(), map.y(), 0.0));
        return Vec3(flat.y(), flat.x(), -map.z());
    }

    double yaw_to_ned(double yaw) const
    {
        return uav_core::wrap_angle(0.5 * uav_core::kPi - yaw - turn);
    }

    double yaw_to_map(double heading) const
    {
        return uav_core::wrap_angle(0.5 * uav_core::kPi - heading - turn);
    }

    // PX4 的姿态：前右下 到 北东地
    Quat attitude_to_map(const Quat& q) const
    {
        const double h = std::sqrt(0.5);
        const Quat enu_from_ned(0.0, h, h, 0.0), frd_from_flu(0.0, 1.0, 0.0, 0.0);
        return (uav_core::quat_from_yaw(-turn) * enu_from_ned * q * frd_from_flu).normalized();
    }

    // 角速度：前右下 到 前左上
    static Vec3 rate_to_flu(const Vec3& w)
    {
        return Vec3(w.x(), -w.y(), -w.z());
    }

private:
    double turn;
};
} // namespace uav_autopilot

#endif // UAV_AUTOPILOT__PX4_FRAMES_HPP_
