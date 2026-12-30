#ifndef UAV_AUTOPILOT__PX4_FRAMES_HPP_
#define UAV_AUTOPILOT__PX4_FRAMES_HPP_

#include <cmath>

#include "uav_core/types.hpp"

/*
    PX4 的北东地、前右下，和这里的 map、前左上互相换算
    ---map_yaw：map 的 x 轴从正东逆时针转了多少。仿真里是 0，真的线路按走向填
    ---PX4 把地球当成半径 6371 km 的球，东西方向 100 m 会差 0.3 m，set_latitude 以后按 WGS84 椭球改过来
*/
namespace uav_autopilot
{
using uav_core::Mat3;
using uav_core::Quat;
using uav_core::Vec3;

// 纬度、经度 度，海拔 m
struct GeoPoint
{
    double lat = 0.0, lon = 0.0, alt = 0.0;
};

class Px4Frames
{
public:
    explicit Px4Frames(double map_yaw = 0.0): turn(map_yaw)
    {
    }

    void set_latitude(double lat)
    {
        constexpr double sphere = 6371000.0; // PX4 用的地球半径
        scale_east = radius_east(lat) / sphere;
        scale_north = radius_north(lat) / sphere;
    }

    Vec3 to_map(const Vec3& ned) const
    {
        return enu_to_map(Vec3(scale_east * ned.y(), scale_north * ned.x(), -ned.z()));
    }

    Vec3 enu_to_map(const Vec3& enu) const
    {
        return uav_core::rotate_yaw(-turn, enu);
    }

    // p 在 origin 的东、北、上各多远。几百米以内误差不到 1 cm
    static Vec3 enu_between(const GeoPoint& origin, const GeoPoint& p)
    {
        const double lat = origin.lat * uav_core::kPi / 180.0;
        return Vec3((p.lon - origin.lon) * uav_core::kPi / 180.0 * radius_east(origin.lat) * std::cos(lat),
                    (p.lat - origin.lat) * uav_core::kPi / 180.0 * radius_north(origin.lat), p.alt - origin.alt);
    }

    // 有的分量可能是 NaN：水平两个一起换，竖直单独换
    Vec3 to_ned(const Vec3& map) const
    {
        const Vec3 flat = uav_core::rotate_yaw(turn, Vec3(map.x(), map.y(), 0.0));
        return Vec3(flat.y() / scale_north, flat.x() / scale_east, -map.z());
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
    // WGS84 椭球在这个纬度上，东西方向、南北方向的曲率半径
    static double radius_east(double lat)
    {
        const double s = std::sin(lat * uav_core::kPi / 180.0);
        return 6378137.0 / std::sqrt(1.0 - 0.00669437999 * s * s);
    }

    static double radius_north(double lat)
    {
        const double s = std::sin(lat * uav_core::kPi / 180.0);
        return 6378137.0 * (1.0 - 0.00669437999) / std::pow(1.0 - 0.00669437999 * s * s, 1.5);
    }

    double turn;
    double scale_east = 1.0;
    double scale_north = 1.0;
};
} // namespace uav_autopilot

#endif // UAV_AUTOPILOT__PX4_FRAMES_HPP_
