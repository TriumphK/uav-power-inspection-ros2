#ifndef UAV_CORE__FORMATION_HPP_
#define UAV_CORE__FORMATION_HPP_

#include <map>
#include <string>
#include <vector>

#include "uav_core/types.hpp"

/*
    队形：每个位置相对编队中心的偏移（编队的前方是 x，左边是 y，上面是 z），以及相机朝哪边
    ---同一种队形，几架飞机都能排，有人脱队以后剩下的照样能用
    ---谁去哪个位置：让所有人走的距离的平方和最小。这样分的话，大家同时出发、同时到，走直线也不会撞
       （Turpin 等，CAPT，https://doi.org/10.1177/0278364913515307）
*/
namespace uav_core
{
struct Slot
{
    Vec3 offset = Vec3::Zero();
    double yaw = 0.0;            // 相对编队前方转多少，相机要朝向线路时用
    double height = nan_value(); // 不是 NaN 时，不跟着编队升降，一直飞在这个高度
};

struct FormationShape
{
    std::string name = "vee";
    double spacing = 3.0; // 相邻两架隔多远 m
    // 只有 bracket 用：两侧离线路多远，上下两层隔多高，顶上那架飞多高（map 里的高度，不随编队升降），
    // 两侧的相机往前偏多少 rad（停在杆塔前面一点斜着看，绝缘子后面就不是塔身）
    double side = 15.0;
    double gap = 5.5;
    double top = 40.0;
    double look = 0.0;
};

class Formation
{
public:
    static const std::vector<std::string>& names()
    {
        static const std::vector<std::string> list = {"line", "column", "vee", "cross", "bracket"};
        return list;
    }

    static bool known(const std::string& name)
    {
        for (const auto& n : names())
        {
            if (n == name)
            {
                return true;
            }
        }
        return false;
    }

    static std::vector<Slot> slots(const FormationShape& shape, int n)
    {
        std::vector<Slot> out(std::max(0, n));
        const double d = shape.spacing;
        if (shape.name == "bracket")
        {
            return bracket(shape, n);
        }
        for (int i = 0; i < n; ++i)
        {
            Vec3& p = out[i].offset;
            if (shape.name == "line")
            {
                p = Vec3(0.0, ((n - 1) * 0.5 - i) * d, 0.0); // 一字排开
            }
            else if (shape.name == "column")
            {
                p = Vec3(((n - 1) * 0.5 - i) * d, 0.0, 0.0); // 一路纵队
            }
            else if (shape.name == "cross")
            {
                // 五架是中间一架、前后左右各一架；不到五架就围成一圈
                const bool middle = n >= 5;
                const int ring = middle ? n - 1 : n;
                if (middle && i == 0)
                {
                    p = Vec3::Zero();
                }
                else
                {
                    const double a = 2.0 * kPi * (middle ? i - 1 : i) / std::max(1, ring);
                    const double r =
                        n == 1 ? 0.0 : std::max(d / (2.0 * std::sin(kPi / std::max(2, ring))), middle ? d : 0.0);
                    p = Vec3(r * std::cos(a), r * std::sin(a), 0.0);
                }
            }
            else
            {
                // 人字：领头的在最前面，后面左一架右一架
                const int row = (i + 1) / 2;
                const double sign = i % 2 == 1 ? 1.0 : -1.0;
                p = Vec3(-row * d * 0.7071, i == 0 ? 0.0 : sign * row * d * 0.7071, 0.0);
            }
        }
        // 中心挪到原点
        Vec3 mean = Vec3::Zero();
        for (const auto& s : out)
        {
            mean += s.offset;
        }
        for (auto& s : out)
        {
            s.offset -= mean / std::max(1, n);
        }
        return out;
    }

    // 队形里离中心最远的有多远，转弯时限制角速度用
    static double extent(const std::vector<Slot>& slots)
    {
        double r = 0.0;
        for (const auto& s : slots)
        {
            r = std::max(r, std::hypot(s.offset.x(), s.offset.y()));
        }
        return r;
    }

    // 指派：cost[i][j] 是第 i 架去第 j 个位置的代价，返回每一架去哪个位置。匈牙利算法
    static std::vector<int> assign(const std::vector<std::vector<double>>& cost)
    {
        const int n = static_cast<int>(cost.size());
        std::vector<double> u(n + 1, 0.0), v(n + 1, 0.0);
        std::vector<int> p(n + 1, 0), way(n + 1, 0);
        for (int i = 1; i <= n; ++i)
        {
            p[0] = i;
            int j0 = 0;
            std::vector<double> least(n + 1, 1e18);
            std::vector<char> used(n + 1, 0);
            do
            {
                used[j0] = 1;
                const int i0 = p[j0];
                int j1 = 0;
                double delta = 1e18;
                for (int j = 1; j <= n; ++j)
                {
                    if (used[j])
                    {
                        continue;
                    }
                    const double c = cost[i0 - 1][j - 1] - u[i0] - v[j];
                    if (c < least[j])
                    {
                        least[j] = c;
                        way[j] = j0;
                    }
                    if (least[j] < delta)
                    {
                        delta = least[j];
                        j1 = j;
                    }
                }
                for (int j = 0; j <= n; ++j)
                {
                    if (used[j])
                    {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    }
                    else
                    {
                        least[j] -= delta;
                    }
                }
                j0 = j1;
            } while (p[j0] != 0);
            do
            {
                const int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0);
        }
        std::vector<int> out(n, -1);
        for (int j = 1; j <= n; ++j)
        {
            out[p[j] - 1] = j - 1;
        }
        return out;
    }

    static std::vector<int> assign(const std::vector<Vec3>& from, const std::vector<Vec3>& to)
    {
        std::vector<std::vector<double>> cost(from.size(), std::vector<double>(to.size(), 0.0));
        for (size_t i = 0; i < from.size(); ++i)
        {
            for (size_t j = 0; j < to.size(); ++j)
            {
                cost[i][j] = (from[i] - to[j]).squaredNorm();
            }
        }
        return assign(cost);
    }

private:
    // 把线路围在中间：左右两侧各一层或者两层，顶上一架往下看。编队的前方就是线路的走向
    static std::vector<Slot> bracket(const FormationShape& s, int n)
    {
        std::vector<Slot> out;
        const auto add = [&out](double y, double z, double yaw)
        {
            Slot slot;
            slot.offset = Vec3(0.0, y, z);
            slot.yaw = yaw;
            out.push_back(slot);
        };
        const auto above = [&out](double height)
        {
            Slot slot;
            slot.height = height;
            out.push_back(slot);
        };
        const double left = -kPi / 2.0 + s.look, right = kPi / 2.0 - s.look; // 左侧的往右看，右侧的往左看
        if (n >= 4)
        {
            add(s.side, 0.5 * s.gap, left);
            add(s.side, -0.5 * s.gap, left);
            add(-s.side, 0.5 * s.gap, right);
            add(-s.side, -0.5 * s.gap, right);
        }
        else if (n >= 1)
        {
            add(s.side, 0.0, left);
            if (n >= 2)
            {
                add(-s.side, 0.0, right);
            }
        }
        if (n == 3 || n >= 5)
        {
            above(s.top);
        }
        for (int i = static_cast<int>(out.size()); i < n; ++i)
        {
            above(s.top + (i - 4) * s.spacing);
        }
        return out;
    }
};
} // namespace uav_core

#endif // UAV_CORE__FORMATION_HPP_
