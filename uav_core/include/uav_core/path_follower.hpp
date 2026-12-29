#ifndef UAV_CORE__PATH_FOLLOWER_HPP_
#define UAV_CORE__PATH_FOLLOWER_HPP_

#include <vector>

#include "uav_core/types.hpp"

/*
    沿着一串航点走，给出每一刻的位置、速度、加速度
    ---拐弯的地方用圆弧接上，进弯以前先减速；要停的航点停稳了再走
    ---走多快可以随时打折（编队里有人跟不上就慢下来），打折也是平滑的
*/
namespace uav_core
{
struct PathPoint
{
    Vec3 p = Vec3::Zero();
    double yaw = nan_value(); // NaN：朝着走的方向
    double hold = 0.0;        // 停多久 s
    bool stop = false;        // 要不要停
};

struct PathLimits
{
    double speed = 3.0;
    double acc = 1.5;
    double lateral_acc = 2.0;
    double corner = 3.0; // 拐弯处最多提前多远开始转 m
};

class PathFollower
{
public:
    void set(const std::vector<PathPoint>& points, const PathLimits& path_limits)
    {
        limits = path_limits;
        nodes.clear();
        counts.clear();
        for (const auto& p : points)
        {
            // 重合的点并到一起，停留时间留长的
            if (!nodes.empty() && (nodes.back().p - p.p).norm() < 0.02)
            {
                nodes.back().hold = std::max(nodes.back().hold, p.hold);
                nodes.back().stop = nodes.back().stop || p.stop || p.hold > 0.0;
                if (std::isfinite(p.yaw))
                {
                    nodes.back().yaw = p.yaw;
                }
                ++counts.back();
                continue;
            }
            nodes.push_back(p);
            counts.push_back(counts.empty() ? 1 : counts.back() + 1);
            nodes.back().stop = p.stop || p.hold > 0.0;
        }
        build();
        s = 0.0;
        speed_now = 0.0;
        acc_now = 0.0;
        next_stop = 0;
        waiting = 0.0;
        passed = 0;
        while (next_stop < stops.size() && stops[next_stop].s <= 1e-6)
        {
            waiting = std::max(waiting, stops[next_stop].hold);
            passed = stops[next_stop].index + 1;
            ++next_stop;
        }
        start_turning();
    }

    void set_speed(double speed)
    {
        limits.speed = std::max(0.05, speed);
        make_profile();
    }

    // factor：0 到 1，走慢一点或者停下来等。facing：机头已经朝着 goal_yaw 了
    void step(double dt, double factor = 1.0, bool facing = true)
    {
        if (samples.empty())
        {
            return;
        }
        if (turning)
        {
            // 停下的航点指定了朝向，转到位才算到，停留时间也从这时算起
            speed_now = 0.0;
            acc_now = 0.0;
            turning_time += dt;
            turning = !facing && turning_time < 6.0;
            return;
        }
        if (waiting > 0.0)
        {
            speed_now = 0.0;
            acc_now = 0.0;
            waiting -= factor > 0.5 ? dt : 0.0; // 还没到齐就不算停留时间
            return;
        }
        const double want = std::min(allowed(s), limits.speed * clamp(factor, 0.0, 1.0));
        const double before = speed_now;
        speed_now = clamp(want, speed_now - 1.5 * limits.acc * dt, speed_now + limits.acc * dt);
        speed_now = std::max(0.0, speed_now);
        acc_now = dt > 0.0 ? (speed_now - before) / dt : 0.0;
        s += speed_now * dt;
        // 剩下的不到半步，就算到了
        const double goal = next_stop < stops.size() ? stops[next_stop].s : length;
        if (goal - s < 0.004 || goal - s < 0.5 * speed_now * dt)
        {
            s = goal;
            if (next_stop < stops.size())
            {
                speed_now = 0.0;
                acc_now = 0.0;
                waiting = stops[next_stop].hold;
                passed = stops[next_stop].index + 1;
                ++next_stop;
                start_turning();
            }
        }
        while (passed < nodes.size() && !nodes[passed].stop && node_s[passed] <= s + 1e-6)
        {
            ++passed;
        }
    }

    bool empty() const
    {
        return samples.empty();
    }

    bool finished() const
    {
        return samples.empty() || (s >= length - 1e-6 && waiting <= 0.0 && !turning);
    }

    // 已经到了几个航点，按传进来的那一串数，合并掉的也算
    size_t reached() const
    {
        return passed == 0 || counts.empty() ? 0 : counts[std::min(passed, counts.size()) - 1];
    }

    bool holding() const
    {
        return waiting > 0.0 && !turning;
    }

    double remaining() const
    {
        return length - s;
    }

    double total_length() const
    {
        return length;
    }

    Vec3 position() const
    {
        return at(s).p;
    }

    Vec3 velocity() const
    {
        return at(s).t * speed_now;
    }

    Vec3 acceleration() const
    {
        const Sample k = at(s);
        return k.t * acc_now + k.n * (speed_now * speed_now);
    }

    // 走的方向，水平方向不动时返回 NaN
    double heading() const
    {
        const Vec3 t = at(s).t;
        return std::hypot(t.x(), t.y()) > 0.2 ? std::atan2(t.y(), t.x()) : nan_value();
    }

    // 正在去的航点要求的朝向
    double goal_yaw() const
    {
        if (nodes.empty())
        {
            return nan_value();
        }
        size_t k = std::min(passed, nodes.size() - 1);
        if ((waiting > 0.0 || turning) && passed > 0)
        {
            k = passed - 1;
        }
        return nodes[k].yaw;
    }

    // 按现在的限速走完还要多久，不含停留
    double time_left() const
    {
        double t = 0.0;
        for (size_t i = static_cast<size_t>(s / step_size); i + 1 < samples.size(); ++i)
        {
            t += step_size / std::max(0.05, 0.5 * (profile[i] + profile[i + 1]));
        }
        return t;
    }

private:
    void start_turning()
    {
        turning = passed > 0 && std::isfinite(nodes[passed - 1].yaw);
        turning_time = 0.0;
    }

    struct Sample
    {
        Vec3 p = Vec3::Zero();
        Vec3 t = Vec3::Zero(); // 切线
        Vec3 n = Vec3::Zero(); // 曲率向量
    };
    struct Stop
    {
        double s = 0.0;
        double hold = 0.0;
        size_t index = 0;
    };

    void build()
    {
        samples.clear();
        stops.clear();
        node_s.assign(nodes.size(), 0.0);
        length = 0.0;
        if (nodes.empty())
        {
            return;
        }
        // 直线段和圆弧
        std::vector<Piece> pieces;
        Vec3 from = nodes[0].p;
        for (size_t i = 1; i < nodes.size(); ++i)
        {
            const Vec3 d = nodes[i].p - nodes[i - 1].p;
            const Vec3 u = d.normalized();
            Vec3 to = nodes[i].p;
            Piece arc;
            bool has_arc = false;
            if (i + 1 < nodes.size() && !nodes[i].stop)
            {
                const Vec3 d2 = nodes[i + 1].p - nodes[i].p;
                const Vec3 w = d2.normalized();
                const double angle = std::acos(clamp(u.dot(w), -1.0, 1.0));
                if (angle > 0.02 && angle < 3.0)
                {
                    const double cut = std::min(limits.corner, 0.45 * std::min(d.norm(), d2.norm()));
                    const double radius = cut / std::tan(0.5 * angle);
                    to = nodes[i].p - u * cut;
                    arc.line = false;
                    arc.from = to;
                    arc.t = u;
                    arc.radius = radius;
                    arc.length = radius * angle;
                    arc.side = (w - u * u.dot(w)).normalized();
                    has_arc = true;
                }
                else if (angle >= 3.0)
                {
                    nodes[i].stop = true; // 掉头，停一下
                }
            }
            Piece line;
            line.from = from;
            line.t = u;
            line.length = (to - from).norm();
            pieces.push_back(line);
            length += line.length;
            node_s[i] = length;
            if (nodes[i].stop)
            {
                stops.push_back(Stop{length, nodes[i].hold, i});
            }
            from = to;
            if (has_arc)
            {
                node_s[i] = length + 0.5 * arc.length;
                pieces.push_back(arc);
                length += arc.length;
                from = arc.point(arc.length);
            }
        }
        if (nodes[0].stop)
        {
            stops.insert(stops.begin(), Stop{0.0, nodes[0].hold, 0});
        }
        if (stops.empty() || stops.back().index + 1 != nodes.size())
        {
            stops.push_back(Stop{length, nodes.back().hold, nodes.size() - 1});
        }
        const size_t count = static_cast<size_t>(std::ceil(length / step_size)) + 2;
        samples.resize(count);
        size_t k = 0;
        double start = 0.0;
        for (size_t i = 0; i < count; ++i)
        {
            const double si = std::min(length, i * step_size);
            while (k + 1 < pieces.size() && si > start + pieces[k].length)
            {
                start += pieces[k].length;
                ++k;
            }
            if (pieces.empty())
            {
                samples[i].p = nodes[0].p;
                continue;
            }
            const double local = clamp(si - start, 0.0, pieces[k].length);
            samples[i].p = pieces[k].point(local);
            samples[i].t = pieces[k].tangent(local);
            samples[i].n = pieces[k].curvature(local);
        }
        make_profile();
    }

    // 每个位置最快能走多快：弯里受横向加速度限制，再从后往前保证来得及减速
    void make_profile()
    {
        profile.assign(samples.size(), limits.speed);
        for (size_t i = 0; i < samples.size(); ++i)
        {
            const double k = samples[i].n.norm();
            if (k > 1e-6)
            {
                profile[i] = std::min(profile[i], std::sqrt(limits.lateral_acc / k));
            }
        }
        for (size_t i = samples.size(); i-- > 0;)
        {
            if (i + 1 < samples.size())
            {
                profile[i] =
                    std::min(profile[i], std::sqrt(profile[i + 1] * profile[i + 1] + 2.0 * limits.acc * step_size));
            }
        }
    }

    // 现在这个位置允许多快。停的地方单独算，刹车留一点余量
    double allowed(double at_s) const
    {
        const size_t i = std::min(profile.size() - 1, static_cast<size_t>(at_s / step_size));
        double v = profile[i];
        const double goal = next_stop < stops.size() ? stops[next_stop].s : length;
        const double left = std::max(0.0, goal - at_s);
        v = std::min(v, std::sqrt(2.0 * 0.8 * limits.acc * left));
        return v;
    }

    Sample at(double at_s) const
    {
        if (samples.empty())
        {
            return Sample();
        }
        const double x = clamp(at_s, 0.0, length) / step_size;
        const size_t i = std::min(samples.size() - 1, static_cast<size_t>(x));
        const size_t j = std::min(samples.size() - 1, i + 1);
        const double a = x - i;
        const double span = std::min(length, j * step_size) - i * step_size;
        const double b = span > 1e-9 ? clamp((clamp(at_s, 0.0, length) - i * step_size) / span, 0.0, 1.0) : 0.0;
        Sample out;
        out.p = samples[i].p + b * (samples[j].p - samples[i].p);
        out.t = samples[i].t + a * (samples[j].t - samples[i].t);
        const double n = out.t.norm();
        out.t = n > 1e-6 ? Vec3(out.t / n) : samples[i].t;
        out.n = samples[i].n + a * (samples[j].n - samples[i].n);
        return out;
    }

    struct Piece
    {
        bool line = true;
        Vec3 from = Vec3::Zero();
        Vec3 t = Vec3::Zero();
        Vec3 side = Vec3::Zero();
        double radius = 0.0;
        double length = 0.0;

        Vec3 point(double x) const
        {
            if (line)
            {
                return from + t * x;
            }
            const double a = x / radius;
            return from + t * (radius * std::sin(a)) + side * (radius * (1.0 - std::cos(a)));
        }

        Vec3 tangent(double x) const
        {
            if (line)
            {
                return t;
            }
            const double a = x / radius;
            return t * std::cos(a) + side * std::sin(a);
        }

        Vec3 curvature(double x) const
        {
            if (line)
            {
                return Vec3::Zero();
            }
            const double a = x / radius;
            return (side * std::cos(a) - t * std::sin(a)) / radius;
        }
    };

    static constexpr double step_size = 0.1;
    std::vector<PathPoint> nodes;
    std::vector<size_t> counts; // 到这个航点为止，原来有几个点
    std::vector<double> node_s;
    std::vector<Sample> samples;
    std::vector<double> profile;
    std::vector<Stop> stops;
    PathLimits limits;
    double length = 0.0;
    double s = 0.0;
    double speed_now = 0.0;
    double acc_now = 0.0;
    double waiting = 0.0;
    bool turning = false;
    double turning_time = 0.0;
    size_t next_stop = 0;
    size_t passed = 0;
};
} // namespace uav_core

#endif // UAV_CORE__PATH_FOLLOWER_HPP_
