#ifndef UAV_CORE__AIRFRAME_HPP_
#define UAV_CORE__AIRFRAME_HPP_

#include <array>
#include <string>

#include "uav_core/types.hpp"

/*
    机型参数：质量、惯量、四个旋翼的位置和推力系数
    ---旋翼的顺序和 PX4 一样：0 右前，1 左后，2 左前，3 右后；0、1 逆时针转，2、3 顺时针转
    ---Gazebo 模型（uav_description）、内置飞控、快速仿真用的是同一份数
*/
namespace uav_core
{
struct Rotor
{
    double x = 0.0;
    double y = 0.0;
    double direction = 1.0; // 从上往下看，逆时针 1，顺时针 -1
};

struct Airframe
{
    std::string name;
    double mass = 1.0;
    Vec3 inertia = Vec3(0.01, 0.01, 0.02);
    std::array<Rotor, 4> rotors;
    double thrust_constant = 1e-5;   // 推力 = k * 转速^2，N / (rad/s)^2
    double moment_constant = 0.016;  // 反扭矩 / 推力，m
    double max_rotor_speed = 1000.0; // rad/s
    double motor_up = 0.0125;        // 电机加速、减速的时间常数 s
    double motor_down = 0.025;
    double drag = 0.1;       // 旋翼阻力，加速度 / 速度，1/s
    double leg_height = 0.2; // 机体原点离地多高算站在地上
    double radius = 0.4;     // 算上桨叶的半径，避碰用
    double battery_wh = 80.0;

    double max_thrust() const
    {
        return 4.0 * thrust_constant * max_rotor_speed * max_rotor_speed;
    }

    double hover_speed() const
    {
        return std::sqrt(mass * kGravity / (4.0 * thrust_constant));
    }

    // PX4 官方的 x500（Holybro X500 V2），轴距 500 mm，再加上相机。室外巡线用
    static Airframe x500()
    {
        Airframe a;
        a.name = "x500";
        a.mass = 2.18;
        a.inertia = Vec3(0.0237, 0.0237, 0.0438);
        const double d = 0.174;
        a.rotors = {Rotor{d, -d, 1.0}, Rotor{-d, d, 1.0}, Rotor{d, d, -1.0}, Rotor{-d, -d, -1.0}};
        a.thrust_constant = 8.54858e-06;
        a.moment_constant = 0.016;
        a.max_rotor_speed = 1000.0;
        a.drag = 0.11;
        a.leg_height = 0.24;
        a.radius = 0.40;
        a.battery_wh = 74.0;
        return a;
    }

    // 照浙大 FAST Lab 的 Fast-Drone-250：轴距 250 mm，5 寸桨，起飞重量约 1.2 kg。室内用，加了桨保护
    static Airframe fast250()
    {
        Airframe a;
        a.name = "fast250";
        a.mass = 1.25;
        a.inertia = Vec3(0.0049, 0.0049, 0.0080);
        const double d = 0.0884;
        a.rotors = {Rotor{d, -d, 1.0}, Rotor{-d, d, 1.0}, Rotor{d, d, -1.0}, Rotor{-d, -d, -1.0}};
        a.thrust_constant = 1.60e-06;
        a.moment_constant = 0.012;
        a.max_rotor_speed = 2300.0;
        a.motor_up = 0.0125;
        a.motor_down = 0.025;
        a.drag = 0.12;
        a.leg_height = 0.09;
        a.radius = 0.22;
        a.battery_wh = 34.0;
        return a;
    }

    static Airframe by_name(const std::string& name)
    {
        return name == "fast250" ? fast250() : x500();
    }
};
} // namespace uav_core

#endif // UAV_CORE__AIRFRAME_HPP_
