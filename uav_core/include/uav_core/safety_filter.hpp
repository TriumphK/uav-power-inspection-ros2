#ifndef UAV_CORE__SAFETY_FILTER_HPP_
#define UAV_CORE__SAFETY_FILTER_HPP_

#include <vector>

#include "uav_core/types.hpp"
#include "uav_core/world_map.hpp"

/*
    避碰：想走的速度不安全时，换成离它最近的安全速度
    ---每一个邻机、障碍物给一条线性约束：朝它走的速度，不能大到刹不住车
       允许的靠近速度 = sqrt(2 * 刹车加速度 * (距离 - 安全距离))，思路取自控制障碍函数
       （Wang、Ames、Egerstedt，IEEE T-RO 2017，https://doi.org/10.1109/TRO.2017.2659727）
    ---和邻机各让一半，不会两个人一起往同一边躲过了头
    ---上下方向放宽一点算：一架在另一架正下方会被下洗气流吹到，所以上下要离得更远
*/
namespace uav_core
{
struct Neighbor
{
    int id = 0;
    double stamp = -1.0;
    Vec3 p = Vec3::Zero();
    Vec3 v = Vec3::Zero();
    double radius = 0.4;
    bool cooperative = true; // 对方也会让；人、不受控的东西填 false
};

struct SafetyConfig
{
    double gap = 0.8;          // 两架的外廓之间至少隔多远 m
    double vertical = 2.0;     // 上下方向的距离除以它再算
    double brake = 2.0;        // 刹车加速度 m/s^2
    double delay = 0.25;       // 反应要多久 s，这段时间里还按原来的速度走
    double neighbor_age = 1.0; // 邻机多久没有消息算失联 s
    double lost_memory = 30.0; // 失联以后还按最后的位置避让多久 s
    double lost_extra = 0.6;   // 失联的多让开多少 m
    double map_extra = 0.1;    // 离固定障碍物的安全距离再多留多少 m，抵消跟踪误差
    double max_xy = 6.0;
    double max_up = 2.5;
    double max_down = 1.8;
};

class SafetyFilter
{
public:
    explicit SafetyFilter(const SafetyConfig& c = SafetyConfig()): config(c)
    {
    }

    SafetyConfig config;

    struct Result
    {
        Vec3 v = Vec3::Zero();
        bool changed = false;
        double closest = 1e9; // 离最近的邻机（外廓之间）还有多远，上下方向没有折算
    };

    Result filter(const Odom& self, double radius, const Vec3& want, const std::vector<Neighbor>& others,
                  const WorldMap* map, double now) const
    {
        Result out;
        planes.clear();
        for (const auto& o : others)
        {
            const double age = now - o.stamp;
            if (age > config.neighbor_age + config.lost_memory)
            {
                continue;
            }
            if (age > config.neighbor_age)
            {
                // 失联的会就地悬停，按它停下来的地方避让，对方不会让
                Neighbor lost = o;
                lost.p += o.v * 0.8;
                lost.v = Vec3::Zero();
                lost.radius += config.lost_extra;
                lost.cooperative = false;
                add_neighbor(self, radius, lost.p, lost);
                continue;
            }
            const Vec3 op = o.p + o.v * std::max(0.0, age);
            out.closest = std::min(out.closest, (self.p - op).norm() - radius - o.radius);
            add_neighbor(self, radius, op, o);
        }
        if (map)
        {
            const double range = config.max_xy * config.max_xy / (2.0 * config.brake) + 1.0;
            for (const auto& n : map->around(self.p, range + radius))
            {
                // 固定的东西，全部由自己让
                add_plane(n.away, -allowed(n.distance - radius - n.keep - config.map_extra));
            }
            add_plane(Vec3::UnitX(), -allowed(self.p.x() - map->fence.lo.x() - radius));
            add_plane(-Vec3::UnitX(), -allowed(map->fence.hi.x() - radius - self.p.x()));
            add_plane(Vec3::UnitY(), -allowed(self.p.y() - map->fence.lo.y() - radius));
            add_plane(-Vec3::UnitY(), -allowed(map->fence.hi.y() - radius - self.p.y()));
            add_plane(-Vec3::UnitZ(), -allowed(std::min(map->fence.hi.z(), map->ceiling - radius) - self.p.z()));
        }
        Vec3 goal = limit_velocity(want, config.max_xy, config.max_up, config.max_down);
        out.v = solve(goal);
        out.changed = (out.v - want).norm() > 0.02;
        return out;
    }

private:
    struct Plane
    {
        Vec3 n = Vec3::Zero(); // n * v >= b
        double b = 0.0;
    };

    // 还剩 gap 这么远时，最多能以多快靠近。已经太近了就要以一定速度离开
    double allowed(double gap) const
    {
        if (gap <= 0.0)
        {
            return std::max(-1.0, 1.5 * gap);
        }
        // v * delay + v^2 / (2 * brake) = gap
        const double a = config.brake, t = config.delay;
        return -a * t + std::sqrt(a * a * t * t + 2.0 * a * gap);
    }

    void add_neighbor(const Odom& self, double radius, const Vec3& op, const Neighbor& o) const
    {
        const double k = config.vertical;
        Vec3 d = self.p - op;
        d.z() /= k;
        double dist = d.norm();
        if (dist < 1e-3)
        {
            d = Vec3(self.p.x() > op.x() ? 1.0 : -1.0, 0.0, 0.0) * 1e-3;
            dist = 1e-3;
        }
        // 折算过的距离对自己速度的导数
        Vec3 n = d / dist;
        n.z() /= k;
        const double scale = n.norm();
        n /= scale;
        const double limit = allowed(dist - radius - o.radius - config.gap) / scale;
        if (o.cooperative)
        {
            // 两边都以平均速度为准，各让一半
            const double common = 0.5 * n.dot(self.v + o.v);
            add_plane(n, common - 0.5 * limit);
        }
        else
        {
            add_plane(n, n.dot(o.v) - limit);
        }
    }

    void add_plane(const Vec3& n, double b) const
    {
        if (b > -20.0)
        {
            planes.push_back(Plane{n, b});
        }
    }

    bool inside(const Vec3& v, double slack) const
    {
        for (const auto& p : planes)
        {
            if (p.n.dot(v) < p.b - slack - 1e-7)
            {
                return false;
            }
        }
        return true;
    }

    // 离 goal 最近、又满足所有约束的速度。三维里最多三个约束同时起作用，直接逐个试
    Vec3 solve(const Vec3& goal) const
    {
        if (inside(goal, 0.0))
        {
            return goal;
        }
        double slack = 0.0;
        for (int round = 0; round < 12; ++round)
        {
            Vec3 best = goal;
            double least = 1e18;
            const int m = static_cast<int>(planes.size());
            const auto consider = [&](const Vec3& v)
            {
                const double d = (v - goal).squaredNorm();
                if (d < least && v.allFinite() && inside(v, slack))
                {
                    least = d;
                    best = v;
                }
            };
            for (int i = 0; i < m; ++i)
            {
                const Plane& a = planes[i];
                const double ba = a.b - slack;
                consider(goal + a.n * (ba - a.n.dot(goal)));
                for (int j = i + 1; j < m; ++j)
                {
                    const Plane& c = planes[j];
                    const double bc = c.b - slack, g = a.n.dot(c.n), det = 1.0 - g * g;
                    if (det > 1e-6)
                    {
                        const double ra = ba - a.n.dot(goal), rc = bc - c.n.dot(goal);
                        consider(goal + a.n * ((ra - g * rc) / det) + c.n * ((rc - g * ra) / det));
                    }
                    for (int k = j + 1; k < m; ++k)
                    {
                        Mat3 nn;
                        nn.row(0) = a.n.transpose();
                        nn.row(1) = c.n.transpose();
                        nn.row(2) = planes[k].n.transpose();
                        if (std::abs(nn.determinant()) > 1e-4)
                        {
                            consider(nn.inverse() * Vec3(ba, bc, planes[k].b - slack));
                        }
                    }
                }
            }
            if (least < 1e17)
            {
                return limit_velocity(best, 1.2 * config.max_xy, config.max_up, config.max_down);
            }
            // 没有全都满足的办法（被围住了），一起放宽一点再试
            slack = slack == 0.0 ? 0.05 : slack * 1.7;
        }
        return Vec3::Zero();
    }

    mutable std::vector<Plane> planes;
};
} // namespace uav_core

#endif // UAV_CORE__SAFETY_FILTER_HPP_
