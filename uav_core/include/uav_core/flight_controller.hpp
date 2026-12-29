#ifndef UAV_CORE__FLIGHT_CONTROLLER_HPP_
#define UAV_CORE__FLIGHT_CONTROLLER_HPP_

#include <array>

#include "uav_core/airframe.hpp"
#include "uav_core/types.hpp"

/*
    级联控制：位置 -> 速度 -> 加速度（推力方向）-> 姿态 -> 角速度 -> 四个电机的转速
    ---结构和 PX4 的多旋翼控制一样，接的目标也一样：位置、速度、加速度、航向，不用的填 NaN
    ---Gazebo 里的内置飞控和快速仿真共用这一份
*/
namespace uav_core
{
struct ControllerGains
{
    double pos_xy = 1.2, pos_z = 1.4;                   // 1/s
    double vel_xy = 3.2, vel_z = 5.0;                   // 1/s
    double vel_i_xy = 0.8, vel_i_z = 1.5;               // 1/s^2
    double att = 9.0, att_yaw = 2.8;                    // 1/s
    double rate = 26.0, rate_yaw = 9.0;                 // 1/s
    double max_rate = 4.0, max_yaw_rate = 1.6;          // rad/s
    double max_tilt = 0.61;                             // rad，35 度
    double max_xy = 10.0, max_up = 3.0, max_down = 2.0; // m/s
    double max_acc_up = 5.0, max_acc_down = 5.0;        // m/s^2
};

class FlightController
{
public:
    explicit FlightController(const Airframe& airframe = Airframe::x500(),
                              const ControllerGains& g = ControllerGains()):
        gains(g),
        frame(airframe)
    {
        // 推力、力矩 = M * 四个旋翼的推力
        Eigen::Matrix4d m;
        for (int i = 0; i < 4; ++i)
        {
            m(0, i) = 1.0;
            m(1, i) = frame.rotors[i].y;
            m(2, i) = -frame.rotors[i].x;
            m(3, i) = -frame.rotors[i].direction * frame.moment_constant;
        }
        mixer = m.inverse();
    }

    void reset()
    {
        integral.setZero();
    }

    // 返回四个旋翼的转速 rad/s。on_ground 时不积分，免得在地上越积越多
    std::array<double, 4> update(const Odom& s, const Setpoint& sp, double dt, bool on_ground)
    {
        const Vec3 acc = acceleration(s, sp, dt, on_ground);
        return attitude(s, acc, sp, dt);
    }

    // 上一次算出来的总推力，N。判断有没有落地用
    double thrust() const
    {
        return last_thrust;
    }

    ControllerGains gains;

private:
    Vec3 acceleration(const Odom& s, const Setpoint& sp, double dt, bool on_ground)
    {
        Vec3 vel = Vec3::Zero();
        bool vel_ok[3];
        for (int k = 0; k < 3; ++k)
        {
            vel_ok[k] = std::isfinite(sp.v[k]) || std::isfinite(sp.p[k]);
            vel[k] = std::isfinite(sp.v[k]) ? sp.v[k] : 0.0;
        }
        // 位置误差换成速度，水平方向一起限制，不会走成折线
        Vec3 fix = Vec3::Zero();
        if (std::isfinite(sp.p.x()) && std::isfinite(sp.p.y()))
        {
            fix.x() = gains.pos_xy * (sp.p.x() - s.p.x());
            fix.y() = gains.pos_xy * (sp.p.y() - s.p.y());
        }
        if (std::isfinite(sp.p.z()))
        {
            fix.z() = gains.pos_z * (sp.p.z() - s.p.z());
        }
        vel = limit_velocity(vel + fix, gains.max_xy, gains.max_up, gains.max_down);

        Vec3 acc = Vec3::Zero();
        for (int k = 0; k < 3; ++k)
        {
            const double ff = std::isfinite(sp.a[k]) ? sp.a[k] : 0.0;
            if (!vel_ok[k])
            {
                acc[k] = ff; // 只给了加速度
                continue;
            }
            const double kp = k < 2 ? gains.vel_xy : gains.vel_z, ki = k < 2 ? gains.vel_i_xy : gains.vel_i_z;
            const double err = vel[k] - s.v[k];
            if (!on_ground)
            {
                integral[k] = clamp(integral[k] + ki * err * dt, -3.0, 3.0);
            }
            acc[k] = ff + kp * err + integral[k];
        }
        acc.z() = clamp(acc.z(), -gains.max_acc_down, gains.max_acc_up);
        // 倾角限制：先保证竖直方向，再分给水平方向
        const double up = acc.z() + kGravity;
        const double h = std::hypot(acc.x(), acc.y()), h_max = up * std::tan(gains.max_tilt);
        if (h > h_max)
        {
            acc.x() *= h_max / h;
            acc.y() *= h_max / h;
        }
        return acc;
    }

    std::array<double, 4> attitude(const Odom& s, const Vec3& acc, const Setpoint& sp, double /*dt*/)
    {
        const Vec3 force = frame.mass * (acc + Vec3(0.0, 0.0, kGravity));
        const Mat3 r = s.q.toRotationMatrix();
        const double thrust = std::max(0.0, force.dot(r.col(2)));

        // 航向差得多时一点一点转，免得影响横滚俯仰
        const double yaw_error = std::isfinite(sp.yaw) ? wrap_angle(sp.yaw - s.yaw()) : 0.0;
        const double yaw = s.yaw() + clamp(yaw_error, -0.6, 0.6);
        const double yaw_rate = std::isfinite(sp.yaw_rate) ? sp.yaw_rate : 0.0;
        const Vec3 zb = force.norm() > 1e-6 ? Vec3(force.normalized()) : Vec3(Vec3::UnitZ());
        const Vec3 xc(std::cos(yaw), std::sin(yaw), 0.0);
        Vec3 yb = zb.cross(xc);
        yb = yb.norm() > 1e-6 ? Vec3(yb.normalized()) : Vec3(r.col(1));
        Mat3 rd;
        rd.col(0) = yb.cross(zb);
        rd.col(1) = yb;
        rd.col(2) = zb;

        // 先把推力方向转对，航向慢慢跟
        const Quat qd(rd);
        Quat qe = s.q.conjugate() * qd;
        if (qe.w() < 0.0)
        {
            qe.coeffs() *= -1.0;
        }
        Vec3 rate = 2.0 * gains.att * qe.vec();
        rate.x() = clamp(rate.x(), -gains.max_rate, gains.max_rate);
        rate.y() = clamp(rate.y(), -gains.max_rate, gains.max_rate);
        rate.z() = clamp(2.0 * gains.att_yaw * qe.z() + yaw_rate, -gains.max_yaw_rate, gains.max_yaw_rate);

        const Vec3 err = rate - s.w;
        const Vec3 want(gains.rate * err.x(), gains.rate * err.y(), gains.rate_yaw * err.z());
        const Vec3 torque = frame.inertia.cwiseProduct(want) + s.w.cross(frame.inertia.cwiseProduct(s.w));
        last_thrust = thrust;
        return allocate(thrust, torque);
    }

    // 分给四个电机。超出能力时先放弃航向，再放弃一部分横滚俯仰，总推力尽量保住
    std::array<double, 4> allocate(double thrust, Vec3 torque)
    {
        const double f_max = frame.thrust_constant * frame.max_rotor_speed * frame.max_rotor_speed;
        const double f_min = 0.0;
        thrust = clamp(thrust, 0.02 * 4.0 * f_max, 0.95 * 4.0 * f_max);
        const Eigen::Vector4d base = mixer.col(0) * thrust;
        const Eigen::Vector4d tilt = mixer.col(1) * torque.x() + mixer.col(2) * torque.y();
        const Eigen::Vector4d turn = mixer.col(3) * torque.z();
        const double k_tilt = scale(base, tilt, f_min, f_max);
        const Eigen::Vector4d part = base + k_tilt * tilt;
        const double k_turn = scale(part, turn, f_min, f_max);
        const Eigen::Vector4d f = part + k_turn * turn;
        std::array<double, 4> out;
        for (int i = 0; i < 4; ++i)
        {
            out[i] = std::sqrt(clamp(f[i], f_min, f_max) / frame.thrust_constant);
        }
        return out;
    }

    static double scale(const Eigen::Vector4d& base, const Eigen::Vector4d& add, double lo, double hi)
    {
        double k = 1.0;
        for (int i = 0; i < 4; ++i)
        {
            if (add[i] > 1e-12)
            {
                k = std::min(k, (hi - base[i]) / add[i]);
            }
            else if (add[i] < -1e-12)
            {
                k = std::min(k, (lo - base[i]) / add[i]);
            }
        }
        return clamp(k, 0.0, 1.0);
    }

    Airframe frame;
    Eigen::Matrix4d mixer = Eigen::Matrix4d::Identity();
    Vec3 integral = Vec3::Zero();
    double last_thrust = 0.0;
};
} // namespace uav_core

#endif // UAV_CORE__FLIGHT_CONTROLLER_HPP_
