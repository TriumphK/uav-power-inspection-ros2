#ifndef UAV_CORE__FAST_WORLD_HPP_
#define UAV_CORE__FAST_WORLD_HPP_

#include <deque>
#include <string>
#include <vector>

#include "uav_core/landing_pad.hpp"
#include "uav_core/quad_sim.hpp"
#include "uav_core/simple_autopilot.hpp"

/*
    不用 Gazebo 的快速仿真：几架无人机、停机坪、会走的平台、向下的相机能不能看到标识
    ---一秒钟的飞行只要零点几毫秒，反复试、训练强化学习都靠它
*/
namespace uav_core
{
// 会走的平台：直线、圆、8 字，或者随机地变速转弯
class PlatformSim
{
public:
    enum class Motion
    {
        Still,
        Line,
        Circle,
        Eight,
        Wander
    };

    void start(Motion m, const Vec3& p, double yaw, double speed_, double size_, Random& random)
    {
        motion = m;
        origin = p;
        pos = p;
        heading = yaw;
        start_yaw = yaw;
        speed = speed_;
        size = size_;
        turn = 0.0;
        turning = false;
        now_speed = m == Motion::Wander ? speed * random.uniform(0.3, 1.0) : speed;
        change_at = 0.0;
        t = 0.0;
        vel = Vec3::Zero();
    }

    void step(double dt, Random& random)
    {
        t += dt;
        double want_speed = speed, want_turn = 0.0;
        switch (motion)
        {
            case Motion::Still:
                want_speed = 0.0;
                break;
            case Motion::Line:
            {
                // 来回走，走到头慢下来转身，转到对着起点再往回走
                const Vec3 back = origin - pos;
                const double off = wrap_angle(std::atan2(back.y(), back.x()) - heading);
                turning = turning ? std::abs(off) > 0.1 : back.norm() > size && std::abs(off) > 0.5 * kPi;
                if (turning)
                {
                    want_turn = clamp(2.0 * off, -0.8, 0.8);
                    want_speed = 0.3 * speed;
                }
                break;
            }
            case Motion::Circle:
                want_turn = speed / std::max(0.5, size);
                break;
            case Motion::Eight:
                want_turn =
                    (std::fmod(t * speed / (2.0 * kPi * size), 2.0) < 1.0 ? 1.0 : -1.0) * speed / std::max(0.5, size);
                break;
            case Motion::Wander:
                if (t > change_at)
                {
                    change_at = t + random.uniform(1.5, 5.0);
                    goal_speed = speed * random.uniform(0.0, 1.0);
                    goal_turn = random.uniform(-0.5, 0.5);
                }
                want_speed = goal_speed;
                want_turn = goal_turn;
                break;
        }
        const double acc = 0.6, turn_acc = 1.5;
        now_speed += clamp(want_speed - now_speed, -acc * dt, acc * dt);
        turn += clamp(want_turn - turn, -turn_acc * dt, turn_acc * dt);
        heading = wrap_angle(heading + turn * dt);
        vel = Vec3(now_speed * std::cos(heading), now_speed * std::sin(heading), 0.0);
        pos += vel * dt;
    }

    // 现在该给底盘多大的前进速度、转弯速度。Gazebo 里的平台按它走，位置由 pos、heading 填进来
    double forward_speed() const
    {
        return now_speed;
    }

    double turn_speed() const
    {
        return turn;
    }

    static Motion by_name(const std::string& name)
    {
        return name == "line"     ? Motion::Line
               : name == "circle" ? Motion::Circle
               : name == "eight"  ? Motion::Eight
               : name == "wander" ? Motion::Wander
                                  : Motion::Still;
    }

    Vec3 pos = Vec3::Zero();
    Vec3 vel = Vec3::Zero();
    double heading = 0.0;

private:
    Motion motion = Motion::Still;
    Vec3 origin = Vec3::Zero();
    double start_yaw = 0.0;
    double speed = 0.0;
    double size = 5.0;
    double turn = 0.0;
    bool turning = false;
    double now_speed = 0.0;
    double goal_speed = 0.0;
    double goal_turn = 0.0;
    double change_at = 0.0;
    double t = 0.0;
};

// 向下的相机能不能看到标识，看到的误差多大
struct MarkerCamera
{
    double fx = 381.0; // 640 x 480，水平视角 80 度
    double half_w = 320.0;
    double half_h = 240.0;
    double rate = 15.0;       // Hz
    double latency = 0.09;    // 拍照到算出结果 s
    double miss = 0.05;       // 看得到也有这么大的可能漏掉
    double min_pixels = 22.0; // 边框至少多少个像素才认得出
    double mount = -0.05;     // 装在机体原点下面多少 m

    bool sees(const Odom& s, const PadInfo& pad, bool outer) const
    {
        const MarkerTag tag = MarkerLayout::tag(pad.size, outer);
        const Mat3 r = s.q.toRotationMatrix().transpose();
        const Vec3 eye = s.p + s.q * Vec3(0.0, 0.0, mount);
        double u0 = 0.0, v0 = 0.0, side = 1e9;
        for (int i = 0; i < 5; ++i)
        {
            const Vec3 world = pad.p + rotate_yaw(pad.yaw, tag.corners[i % 4]);
            const Vec3 c = r * (world - eye); // 机体系，往下看是 -z
            if (c.z() > -0.03)
            {
                return false;
            }
            const double u = -fx * c.y() / -c.z(), v = -fx * c.x() / -c.z();
            if (std::abs(u) > half_w - 3.0 || std::abs(v) > half_h - 3.0)
            {
                return false;
            }
            if (i > 0)
            {
                side = std::min(side, std::hypot(u - u0, v - v0));
            }
            u0 = u;
            v0 = v;
        }
        return side > min_pixels;
    }
};

class FastWorld
{
public:
    struct Uav
    {
        QuadSim body;
        SimpleAutopilot autopilot;
        Setpoint setpoint;
        Vec3 bias = Vec3::Zero(); // 定位的慢漂
        double next_photo = 0.0;
        std::deque<std::pair<double, PadObservation>> photos; // 拍了还没算完的
    };

    std::vector<Uav> uavs;
    std::vector<PadInfo> pads;
    std::vector<PlatformSim> platforms; // pads 里会走的那几个，顺序相同
    Wind wind;
    MarkerCamera camera;
    Random random;
    double now = 0.0;
    double odom_noise = 0.02; // 定位误差 m
    double velocity_noise = 0.04;

    void add_uav(const Airframe& airframe, const Vec3& p, double yaw)
    {
        Uav u;
        u.body = QuadSim(airframe);
        u.autopilot = SimpleAutopilot(airframe);
        u.body.place(p, yaw);
        uavs.push_back(u);
    }

    void step(double dt)
    {
        size_t k = 0;
        for (auto& pad : pads)
        {
            if (pad.moving && k < platforms.size())
            {
                PlatformSim& m = platforms[k++];
                m.step(dt, random);
                pad.p.x() = m.pos.x();
                pad.p.y() = m.pos.y();
                pad.v = m.vel;
                pad.yaw = m.heading;
                pad.stamp = now;
            }
        }
        const Vec3 air = wind.step(dt, random);
        const double a = std::exp(-dt / 8.0);
        for (auto& u : uavs)
        {
            for (int i = 0; i < 3; ++i)
            {
                u.bias[i] = a * u.bias[i] + std::sqrt(1.0 - a * a) * random.gauss(odom_noise);
            }
            const auto rotor = u.autopilot.update(now, measured(u), u.setpoint, dt);
            u.body.step(dt, rotor, air, deck_under(u.body.state.p));
            take_photo(u);
        }
        now += dt;
    }

    // 给上层用的定位：带慢漂和速度噪声
    Odom odom(size_t i)
    {
        Odom s = measured(uavs[i]);
        for (int k = 0; k < 3; ++k)
        {
            s.v[k] += random.gauss(velocity_noise);
        }
        s.stamp = now;
        return s;
    }

    // 这段时间里算出来的标识
    std::vector<PadObservation> observations(size_t i)
    {
        std::vector<PadObservation> out;
        auto& q = uavs[i].photos;
        while (!q.empty() && q.front().first <= now)
        {
            out.push_back(q.front().second);
            q.pop_front();
        }
        return out;
    }

    Deck deck_under(const Vec3& p) const
    {
        Deck d;
        for (const auto& pad : pads)
        {
            const Vec3 local = rotate_yaw(-pad.yaw, p - pad.p);
            const double half = 0.5 * pad.size + 0.1;
            if (std::abs(local.x()) < half && std::abs(local.y()) < half && p.z() > pad.p.z() - 0.1 && pad.p.z() > d.z)
            {
                d.z = pad.p.z();
                d.v = pad.v;
            }
        }
        return d;
    }

private:
    static Odom measured(const Uav& u)
    {
        Odom s = u.body.state;
        s.p += u.bias;
        return s;
    }

    void take_photo(Uav& u)
    {
        if (now < u.next_photo)
        {
            return;
        }
        u.next_photo = now + 1.0 / camera.rate;
        if (u.body.state.p.z() > 40.0)
        {
            return;
        }
        for (const auto& pad : pads)
        {
            if (!pad.marker || (pad.p - u.body.state.p).norm() > 20.0)
            {
                continue;
            }
            const bool outer = camera.sees(u.body.state, pad, true), inner = camera.sees(u.body.state, pad, false);
            if ((!outer && !inner) || random.chance(camera.miss))
            {
                continue;
            }
            // 误差随高度变大；算位置时用的是自己以为的位置，所以慢漂也带进来
            const double h = std::max(0.05, u.body.state.p.z() - pad.p.z());
            PadObservation o;
            o.stamp = now;
            o.id = pad.id;
            o.tags = (outer ? 1 : 0) + (inner ? 1 : 0);
            o.sigma = 0.006 + 0.007 * h;
            o.p = pad.p + u.bias + Vec3(random.gauss(o.sigma), random.gauss(o.sigma), random.gauss(o.sigma));
            o.yaw = wrap_angle(pad.yaw + random.gauss(0.02));
            u.photos.push_back({now + camera.latency * random.uniform(0.7, 1.5), o});
        }
    }
};
} // namespace uav_core

#endif // UAV_CORE__FAST_WORLD_HPP_
