#ifndef UAV_CORE__QUAD_SIM_HPP_
#define UAV_CORE__QUAD_SIM_HPP_

#include <array>

#include "uav_core/airframe.hpp"
#include "uav_core/random.hpp"
#include "uav_core/types.hpp"

/*
    一架四旋翼的刚体仿真：电机一阶滞后、旋翼阻力、风、落地
    ---不用 Gazebo 的快速仿真、单元测试、强化学习训练都用它
*/
namespace uav_core
{
// 落脚的平面：地面、停机坪或者移动平台的顶面
struct Deck
{
    double z = 0.0;
    Vec3 v = Vec3::Zero();
};

class QuadSim
{
public:
    explicit QuadSim(const Airframe& airframe = Airframe::x500()): frame(airframe)
    {
    }

    void place(const Vec3& p, double yaw = 0.0)
    {
        state = Odom();
        state.p = p;
        state.q = quat_from_yaw(yaw);
        rotor.fill(0.0);
        touch = Touch();
        contact = true;
    }

    // 第一次碰到落脚面时的情况
    struct Touch
    {
        bool done = false;
        double sink = 0.0;  // 往下的速度
        double slide = 0.0; // 和落脚面的水平相对速度
        double tilt = 0.0;  // rad
        Vec3 p = Vec3::Zero();
    };

    void step(double dt, const std::array<double, 4>& command, const Vec3& wind, const Deck& deck)
    {
        for (int i = 0; i < 4; ++i)
        {
            const double tau = command[i] > rotor[i] ? frame.motor_up : frame.motor_down;
            rotor[i] += (command[i] - rotor[i]) * (1.0 - std::exp(-dt / tau));
        }
        double thrust = 0.0;
        Vec3 torque = Vec3::Zero();
        for (int i = 0; i < 4; ++i)
        {
            const double f = frame.thrust_constant * rotor[i] * rotor[i];
            thrust += f;
            torque.x() += frame.rotors[i].y * f;
            torque.y() -= frame.rotors[i].x * f;
            torque.z() -= frame.rotors[i].direction * frame.moment_constant * f;
        }
        const Mat3 r = state.q.toRotationMatrix();
        // 旋翼阻力只在桨盘平面内
        Vec3 air = r.transpose() * (state.v - wind);
        air.z() *= 0.3;
        const Vec3 acc = r * (Vec3(0.0, 0.0, thrust / frame.mass) - frame.drag * air) - Vec3(0.0, 0.0, kGravity);
        const Vec3 spin =
            (torque - state.w.cross(frame.inertia.cwiseProduct(state.w))).cwiseQuotient(frame.inertia) - 0.02 * state.w;

        state.v += acc * dt;
        state.p += state.v * dt;
        state.w += spin * dt;
        const double angle = state.w.norm() * dt;
        if (angle > 1e-12)
        {
            state.q = (state.q * Quat(Eigen::AngleAxisd(angle, state.w.normalized()))).normalized();
        }
        land_on(deck, dt, thrust);
    }

    double tilt() const
    {
        return std::acos(clamp((state.q * Vec3::UnitZ()).z(), -1.0, 1.0));
    }

    bool on_deck() const
    {
        return contact;
    }

    Airframe frame;
    Odom state;
    Touch touch;

private:
    void land_on(const Deck& deck, double dt, double thrust)
    {
        const double floor = deck.z + frame.leg_height;
        contact = state.p.z() <= floor + 1e-4;
        if (!contact)
        {
            if (state.p.z() > floor + 0.3)
            {
                touch.done = false; // 飞起来了，下一次再碰到重新记
            }
            return;
        }
        if (!touch.done)
        {
            touch.done = true;
            touch.sink = deck.v.z() - state.v.z();
            touch.slide = std::hypot(state.v.x() - deck.v.x(), state.v.y() - deck.v.y());
            touch.tilt = tilt();
            touch.p = state.p;
        }
        state.p.z() = std::max(state.p.z(), floor);
        state.v.z() = std::max(state.v.z(), deck.v.z());
        // 摩擦带着它跟落脚面一起走，机身被脚架扶正
        const double press = clamp(1.0 - thrust / (frame.mass * kGravity), 0.0, 1.0);
        const Vec3 slip(state.v.x() - deck.v.x(), state.v.y() - deck.v.y(), 0.0);
        const double grip = 0.7 * kGravity * press * dt;
        state.v -= slip.norm() > grip ? Vec3(slip.normalized() * grip) : slip;
        if (press > 0.2)
        {
            state.w *= std::exp(-dt / 0.02);
            const Quat level = quat_from_yaw(state.yaw());
            state.q = state.q.slerp(1.0 - std::exp(-dt / 0.05), level).normalized();
        }
    }

    std::array<double, 4> rotor = {0.0, 0.0, 0.0, 0.0};
    bool contact = true;
};

// 风：平均风加一阶马尔可夫的阵风
class Wind
{
public:
    void set(const Vec3& mean_wind, double gust_sigma, double gust_time = 1.5)
    {
        mean = mean_wind;
        sigma = gust_sigma;
        tau = gust_time;
        gust.setZero();
    }

    Vec3 step(double dt, Random& random)
    {
        const double k = std::exp(-dt / tau);
        for (int i = 0; i < 3; ++i)
        {
            gust[i] = k * gust[i] + std::sqrt(1.0 - k * k) * random.gauss(sigma) * (i < 2 ? 1.0 : 0.4);
        }
        return mean + gust;
    }

private:
    Vec3 mean = Vec3::Zero();
    Vec3 gust = Vec3::Zero();
    double sigma = 0.0;
    double tau = 1.5;
};
} // namespace uav_core

#endif // UAV_CORE__QUAD_SIM_HPP_
