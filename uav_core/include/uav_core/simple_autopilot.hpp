#ifndef UAV_CORE__SIMPLE_AUTOPILOT_HPP_
#define UAV_CORE__SIMPLE_AUTOPILOT_HPP_

#include <array>

#include "uav_core/flight_controller.hpp"

/*
    内置飞控：不装 PX4 时代替它。解锁、上锁、判断落地、目标断了怎么办，做法照 PX4 的 offboard 模式
    ---目标断了 0.5 s：原地悬停；断了 10 s：原地降落
    ---Gazebo 插件和快速仿真共用这一份
*/
namespace uav_core
{
class SimpleAutopilot
{
public:
    explicit SimpleAutopilot(const Airframe& airframe = Airframe::x500()): frame(airframe), controller(airframe)
    {
    }

    void set_battery(double level)
    {
        battery = level;
    }

    std::array<double, 4> update(double now, const Odom& s, const Setpoint& target, double dt)
    {
        std::array<double, 4> stop = {0.0, 0.0, 0.0, 0.0};
        use_energy(dt);
        const bool fresh = target.stamp >= 0.0 && now - target.stamp < lost_hold;
        if (target.kill && fresh)
        {
            armed = false;
        }
        if (!armed)
        {
            rotor = stop;
            landed = true;
            landed_time = 0.0;
            controller.reset();
            if (fresh && target.arm && !target.kill && battery > 0.02)
            {
                armed = true;
                ground_yaw = s.yaw();
            }
            return rotor;
        }

        Setpoint sp = target;
        if (fresh)
        {
            // 两次目标之间按速度往前推，不会一格一格地走
            const double age = clamp(now - target.stamp, 0.0, 0.2);
            for (int k = 0; k < 3; ++k)
            {
                if (std::isfinite(sp.p[k]) && std::isfinite(sp.v[k]))
                {
                    sp.p[k] += sp.v[k] * age;
                }
            }
            hold_set = false;
        }
        else
        {
            if (!hold_set)
            {
                hold_set = true;
                hold = s.p;
                hold_yaw = s.yaw();
            }
            sp = Setpoint();
            sp.arm = true;
            sp.p = hold;
            sp.v = Vec3::Zero();
            sp.yaw = hold_yaw;
            if (now - target.stamp > lost_land)
            {
                sp.p.z() = nan_value();
                sp.v.z() = -0.6;
                sp.arm = false;
            }
        }

        // 在地上而且没有让它往上走，就慢慢转着等
        const bool going_up = (std::isfinite(sp.p.z()) && sp.p.z() > s.p.z() + 0.05) ||
                              (std::isfinite(sp.v.z()) && sp.v.z() > 0.05);
        if (landed && !going_up)
        {
            if (!sp.arm)
            {
                armed = false;
                rotor = stop;
                return rotor;
            }
            controller.reset();
            rotor.fill(0.25 * frame.hover_speed());
            return rotor;
        }
        if (landed && std::isnan(sp.yaw))
        {
            sp.yaw = ground_yaw;
        }
        rotor = controller.update(s, sp, dt, landed);

        // 判断落地：推力明显比重力小，却不往下走
        const bool pushing = controller.thrust() < 0.8 * frame.mass * kGravity;
        if (landed)
        {
            landed_time = 0.0;
            if (controller.thrust() > 1.02 * frame.mass * kGravity && s.v.z() > 0.05)
            {
                landed = false;
            }
        }
        else if (pushing && std::abs(s.v.z()) < 0.12)
        {
            landed_time += dt;
            if (landed_time > 0.25)
            {
                landed = true;
            }
        }
        else
        {
            landed_time = 0.0;
        }
        return rotor;
    }

    AutopilotState state(double now) const
    {
        AutopilotState out;
        out.stamp = now;
        out.ready = battery > 0.02;
        out.armed = armed;
        out.offboard = armed && !hold_set;
        out.landed = landed;
        out.battery = battery;
        return out;
    }

    double lost_hold = 0.5;
    double lost_land = 10.0;
    double avionics_power = 12.0; // 机载电脑、相机的功率 W
    double battery_faster = 1.0;  // 耗电比真的快多少倍，试低电量时用

    const Airframe& airframe() const
    {
        return frame;
    }

    FlightController& flight_controller()
    {
        return controller;
    }

private:
    // 悬停功率按动量理论估，效率取 0.55
    void use_energy(double dt)
    {
        double power = avionics_power;
        const double disk = 2.0 * 1.225 * kPi * std::pow(prop_radius(), 2);
        for (const double w : rotor)
        {
            const double f = frame.thrust_constant * w * w;
            power += std::pow(f, 1.5) / std::sqrt(disk) / 0.55;
        }
        battery = std::max(0.0, battery - battery_faster * power * dt / 3600.0 / frame.battery_wh);
    }

    double prop_radius() const
    {
        return frame.mass > 1.6 ? 0.165 : 0.0635; // 13 寸和 5 寸桨
    }

    Airframe frame;
    FlightController controller;
    std::array<double, 4> rotor = {0.0, 0.0, 0.0, 0.0};
    bool armed = false;
    bool landed = true;
    double landed_time = 0.0;
    double battery = 1.0;
    bool hold_set = false;
    Vec3 hold = Vec3::Zero();
    double hold_yaw = 0.0;
    double ground_yaw = 0.0;
};
} // namespace uav_core

#endif // UAV_CORE__SIMPLE_AUTOPILOT_HPP_
