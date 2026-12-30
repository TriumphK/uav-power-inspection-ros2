#ifndef UAV_CORE__WORLD_MAP_HPP_
#define UAV_CORE__WORLD_MAP_HPP_

#include <queue>
#include <string>
#include <vector>

#include "uav_core/types.hpp"

/*
    已知的障碍物：导线、杆塔用胶囊体（线段加半径），墙、机柜用长方体，再加上能飞的范围
    ---算离得最近的点，给避碰用
    ---规划路线：室外从线路上方翻过去，室内在平面图上绕，风机叶片这种上下左右都有的，在三维格子里找
*/
namespace uav_core
{
struct Capsule
{
    Vec3 a = Vec3::Zero();
    Vec3 b = Vec3::Zero();
    double radius = 0.1;
    double keep = 3.0; // 至少离多远 m
    std::string name;
};

// 平行于坐标轴的长方体，可以绕竖直轴转
struct Box
{
    Vec3 center = Vec3::Zero();
    Vec3 half = Vec3::Constant(0.5);
    double yaw = 0.0;
    double keep = 0.1;
    std::string name;
};

struct Fence
{
    Vec3 lo = Vec3::Constant(-1e6);
    Vec3 hi = Vec3::Constant(1e6);
};

struct Nearest
{
    Vec3 point = Vec3::Zero(); // 障碍物表面离得最近的点
    Vec3 away = Vec3::UnitZ(); // 从障碍物指向无人机
    double distance = 1e9;     // 到表面的距离，在里面是负的
    double keep = 0.0;
};

class WorldMap
{
public:
    std::vector<Capsule> capsules;
    std::vector<Box> boxes;
    Fence fence;
    double ceiling = 1e6; // 室内的吊顶，室外不用管
    bool indoor = false;
    bool weave = false; // 室外也不用非得从上面翻过去，能从中间穿就穿

    static Vec3 closest_on_segment(const Vec3& a, const Vec3& b, const Vec3& p)
    {
        const Vec3 d = b - a;
        const double l2 = d.squaredNorm();
        return l2 < 1e-12 ? a : Vec3(a + d * clamp((p - a).dot(d) / l2, 0.0, 1.0));
    }

    static Nearest nearest(const Capsule& c, const Vec3& p)
    {
        Nearest n;
        const Vec3 q = closest_on_segment(c.a, c.b, p);
        const Vec3 d = p - q;
        const double r = d.norm();
        n.away = r > 1e-6 ? Vec3(d / r) : Vec3(Vec3::UnitZ());
        n.point = q + n.away * c.radius;
        n.distance = r - c.radius;
        n.keep = c.keep;
        return n;
    }

    static Nearest nearest(const Box& b, const Vec3& p)
    {
        Nearest n;
        const Vec3 local = rotate_yaw(-b.yaw, p - b.center);
        Vec3 q = local.cwiseMax(-b.half).cwiseMin(b.half);
        const Vec3 d = local - q;
        const double r = d.norm();
        if (r > 1e-9)
        {
            n.distance = r;
            n.away = rotate_yaw(b.yaw, d / r);
        }
        else
        {
            // 在里面：从最近的一面出去
            int axis = 0;
            double best = 1e9, sign = 1.0;
            for (int k = 0; k < 3; ++k)
            {
                for (const double sg : {-1.0, 1.0})
                {
                    const double gap = b.half[k] - sg * local[k];
                    if (gap < best)
                    {
                        best = gap;
                        axis = k;
                        sign = sg;
                    }
                }
            }
            Vec3 out = Vec3::Zero();
            out[axis] = sign;
            q[axis] = sign * b.half[axis];
            n.distance = -best;
            n.away = rotate_yaw(b.yaw, out);
        }
        n.point = b.center + rotate_yaw(b.yaw, q);
        n.keep = b.keep;
        return n;
    }

    // 所有障碍物里，离得比 range 近的
    std::vector<Nearest> around(const Vec3& p, double range) const
    {
        std::vector<Nearest> out;
        for (const auto& c : capsules)
        {
            const Nearest n = nearest(c, p);
            if (n.distance < range + n.keep)
            {
                out.push_back(n);
            }
        }
        for (const auto& b : boxes)
        {
            const Nearest n = nearest(b, p);
            if (n.distance < range + n.keep)
            {
                out.push_back(n);
            }
        }
        return out;
    }

    // 离安全距离还有多少余量，负的就是太近了
    double margin(const Vec3& p) const
    {
        double m = 1e9;
        for (const auto& c : capsules)
        {
            const Nearest n = nearest(c, p);
            m = std::min(m, n.distance - n.keep);
        }
        for (const auto& b : boxes)
        {
            const Nearest n = nearest(b, p);
            m = std::min(m, n.distance - n.keep);
        }
        return m;
    }

    // 从 a 直着飞到 b，一路上余量都不小于 extra
    bool clear(const Vec3& a, const Vec3& b, double extra) const
    {
        const double length = (b - a).norm();
        double s = 0.0;
        while (true)
        {
            const Vec3 p = length > 1e-9 ? Vec3(a + (b - a) * std::min(1.0, s / length)) : a;
            const double m = margin(p) - extra;
            if (m < 0.0)
            {
                return false;
            }
            if (s >= length)
            {
                return true;
            }
            s += std::max(0.05, m); // 余量有多大就能放心走多远
        }
    }
};

/*
    找一条从 a 到 b 的路，返回中间要经过的点，最后一个是 b。找不到返回空
    ---室外：能直着走就直着走；不行就升到比障碍物都高的地方平移过去，再降下来
    ---室外而且地图上写着 weave：不行就在三维格子里用 A* 找一条近路，从叶片之间穿过去
    ---室内：在当前高度的平面上用 A* 绕，再把多余的点去掉
*/
class RoutePlanner
{
public:
    explicit RoutePlanner(const WorldMap* world_map = nullptr): map(world_map)
    {
    }

    double extra = 0.3;        // 规划时比避碰多留一点余量 m
    double cell = 0.15;        // 室内栅格 m
    double big_cell = 1.0;     // 室外三维格子最小多大 m，地方大时自动放大
    double climb_margin = 2.0; // 翻过去时比安全距离再高多少 m

    std::vector<Vec3> route(const Vec3& a, const Vec3& b) const
    {
        if (!map || map->clear(a, b, slack(a, b)))
        {
            return {b};
        }
        if (map->indoor)
        {
            return around(a, b);
        }
        if (map->weave)
        {
            const auto way = through(a, b);
            if (!way.empty())
            {
                return way;
            }
        }
        return over(a, b);
    }

private:
    // 起点、终点本来就离得近时（比如停机坪旁边），按它们的余量来
    double slack(const Vec3& a, const Vec3& b) const
    {
        return std::min(extra, std::min(map->margin(a), map->margin(b)) - 0.01);
    }

    std::vector<Vec3> over(const Vec3& a, const Vec3& b) const
    {
        // 逐步加高，直到平移的那一段是空的
        double z = std::max(a.z(), b.z());
        const double top = std::min(map->fence.hi.z(), z + 120.0);
        const double e = slack(a, b);
        for (; z <= top; z += 1.0)
        {
            const Vec3 up(a.x(), a.y(), z), across(b.x(), b.y(), z);
            if (map->clear(up, across, extra) && map->clear(a, up, e) && map->clear(across, b, e))
            {
                const double high = std::min(top, z + climb_margin);
                const Vec3 up2(a.x(), a.y(), high), across2(b.x(), b.y(), high);
                return {up2, across2, b};
            }
        }
        return {};
    }

    std::vector<Vec3> through(const Vec3& a, const Vec3& b) const
    {
        const Vec3 lo = map->fence.lo, size = map->fence.hi - map->fence.lo;
        const double step = std::max(big_cell, std::cbrt(size.prod() / 1.5e6)); // 最多一百五十万格
        const int w = static_cast<int>(size.x() / step), h = static_cast<int>(size.y() / step),
                  d = static_cast<int>(size.z() / step);
        if (w <= 0 || h <= 0 || d <= 0 || !size.allFinite() || size.maxCoeff() > 2000.0)
        {
            return {};
        }
        const auto center = [&](int k)
        {
            return Vec3(lo.x() + (k % w + 0.5) * step, lo.y() + (k / w % h + 0.5) * step,
                        lo.z() + (k / (w * h) + 0.5) * step);
        };
        const auto index = [&](const Vec3& p)
        {
            const Vec3 q = (p - lo) / step;
            const int i = static_cast<int>(clamp(std::floor(q.x()), 0.0, w - 1.0));
            const int j = static_cast<int>(clamp(std::floor(q.y()), 0.0, h - 1.0));
            const int l = static_cast<int>(clamp(std::floor(q.z()), 0.0, d - 1.0));
            return (l * h + j) * w + i;
        };
        const size_t total = static_cast<size_t>(w) * h * d;
        std::vector<float> margin(total, -2e9F), cost(total, 1e9F);
        std::vector<int> parent(total, -1);
        const int start = index(a), goal = index(b);
        const double e = std::min(slack(a, b), extra);
        const double need = extra + 0.15 * step;      // 两格中间会比两头离得更近一点
        const double low = std::min({a.z(), b.z(), 3.0}); // 不贴着地面走
        using Item = std::pair<float, int>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
        cost[start] = 0.0F;
        open.push({0.0F, start});
        const Vec3 target = center(goal), first = center(start);
        const auto guess = [&](int k) { return static_cast<float>(1.1 * (center(k) - target).norm()); };
        while (!open.empty())
        {
            const auto [f, k] = open.top();
            open.pop();
            if (k == goal)
            {
                break;
            }
            if (f > cost[k] + guess(k) + 1e-3F)
            {
                continue;
            }
            const int x = k % w, y = k / w % h, z = k / (w * h);
            for (int m = 0; m < 27; ++m)
            {
                const int dx = m % 3 - 1, dy = m / 3 % 3 - 1, dz = m / 9 - 1;
                const int nx = x + dx, ny = y + dy, nz = z + dz;
                if (m == 13 || nx < 0 || ny < 0 || nz < 0 || nx >= w || ny >= h || nz >= d)
                {
                    continue;
                }
                const int n = (nz * h + ny) * w + nx;
                const Vec3 p = center(n);
                if (margin[n] < -1e9F)
                {
                    margin[n] = static_cast<float>(map->margin(p));
                }
                const bool near_end = std::min((p - first).norm(), (p - target).norm()) < 1.8 * step;
                if (n != goal && (margin[n] < (near_end ? std::min(e, need) : need) || p.z() < low))
                {
                    continue;
                }
                const float wall = static_cast<float>(clamp((need + 2.0 - margin[n]) / 2.0, 0.0, 1.0));
                const float c = cost[k] + static_cast<float>(step * std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz))) * (1.0F + 0.3F * wall);
                if (c < cost[n])
                {
                    cost[n] = c;
                    parent[n] = k;
                    open.push({c + guess(n), n});
                }
            }
        }
        if (goal != start && parent[goal] < 0)
        {
            return {};
        }
        std::vector<Vec3> raw = {b};
        for (int k = goal == start ? -1 : parent[goal]; k >= 0 && k != start; k = parent[k])
        {
            raw.push_back(center(k));
        }
        raw.push_back(a);
        std::reverse(raw.begin(), raw.end());
        return straighten(raw, e);
    }

    // 能直接看到的点之间拉直
    std::vector<Vec3> straighten(const std::vector<Vec3>& raw, double e) const
    {
        std::vector<Vec3> out;
        size_t i = 0;
        while (i + 1 < raw.size())
        {
            size_t j = raw.size() - 1;
            while (j > i + 1 && !map->clear(raw[i], raw[j], std::min(extra, 0.8 * extra + 0.2 * e)))
            {
                --j;
            }
            out.push_back(raw[j]);
            i = j;
        }
        return out;
    }

    std::vector<Vec3> around(const Vec3& a, const Vec3& b) const
    {
        const double z = b.z();
        const Vec3 lo = map->fence.lo, hi = map->fence.hi;
        const int w = static_cast<int>(std::ceil((hi.x() - lo.x()) / cell));
        const int h = static_cast<int>(std::ceil((hi.y() - lo.y()) / cell));
        if (w <= 0 || h <= 0 || static_cast<long>(w) * h > 4000000L)
        {
            return {};
        }
        const auto center = [&](int k)
        { return Vec3(lo.x() + (k % w + 0.5) * cell, lo.y() + (k / w + 0.5) * cell, z); };
        const auto index = [&](const Vec3& p)
        {
            const int i = static_cast<int>(clamp(std::floor((p.x() - lo.x()) / cell), 0.0, w - 1.0));
            const int j = static_cast<int>(clamp(std::floor((p.y() - lo.y()) / cell), 0.0, h - 1.0));
            return j * w + i;
        };
        std::vector<float> margin(static_cast<size_t>(w) * h, -2e9F), cost(static_cast<size_t>(w) * h, 1e9F);
        std::vector<int> parent(static_cast<size_t>(w) * h, -1);
        const auto free_margin = [&](int k)
        {
            if (margin[k] < -1e9F)
            {
                margin[k] = static_cast<float>(map->margin(center(k)));
            }
            return margin[k];
        };
        const int start = index(a), goal = index(b);
        const double e = slack(a, b);
        using Item = std::pair<float, int>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
        cost[start] = 0.0F;
        open.push({0.0F, start});
        const Vec3 target = center(goal);
        while (!open.empty())
        {
            const auto [f, k] = open.top();
            open.pop();
            if (k == goal)
            {
                break;
            }
            const float known = cost[k] + static_cast<float>((center(k) - target).norm());
            if (f > known + 1e-3F)
            {
                continue;
            }
            const int x = k % w, y = k / w;
            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const int nx = x + dx, ny = y + dy;
                    if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= w || ny >= h)
                    {
                        continue;
                    }
                    const int n = ny * w + nx;
                    const float m = free_margin(n);
                    // 起点和终点附近放宽，其他地方要留够余量
                    const bool near_end =
                        (center(n) - Vec3(a.x(), a.y(), z)).norm() < 0.6 || (center(n) - target).norm() < 0.6;
                    if (m < (near_end ? std::min(e, extra) : extra) && n != goal)
                    {
                        continue;
                    }
                    // 离墙近的地方代价大一点，尽量走中间
                    const float dist = static_cast<float>(cell * std::sqrt(static_cast<double>(dx * dx + dy * dy)));
                    const float wall = static_cast<float>(clamp((extra + 0.5 - m) / 0.5, 0.0, 1.0));
                    const float c = cost[k] + dist * (1.0F + 1.5F * wall);
                    if (c < cost[n])
                    {
                        cost[n] = c;
                        parent[n] = k;
                        open.push({c + static_cast<float>((center(n) - target).norm()), n});
                    }
                }
            }
        }
        if (goal != start && parent[goal] < 0)
        {
            return {};
        }
        std::vector<Vec3> raw = {b};
        for (int k = goal; k >= 0 && k != start; k = parent[k])
        {
            raw.push_back(center(k));
        }
        raw.push_back(Vec3(a.x(), a.y(), z));
        std::reverse(raw.begin(), raw.end());
        std::vector<Vec3> out = straighten(raw, e);
        if (std::abs(a.z() - z) > 0.3)
        {
            out.insert(out.begin(), Vec3(a.x(), a.y(), z));
        }
        return out;
    }

    const WorldMap* map;
};
} // namespace uav_core

#endif // UAV_CORE__WORLD_MAP_HPP_
