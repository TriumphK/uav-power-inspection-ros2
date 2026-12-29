#ifndef UAV_CORE__FLEET_MANAGER_HPP_
#define UAV_CORE__FLEET_MANAGER_HPP_

#include <algorithm>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "uav_core/fleet_types.hpp"
#include "uav_core/formation.hpp"

/*
    编队管理：管一个虚拟的领航点，算出每架该在哪里
    ---谁在编队里，看每架自己报告的状态：愿意进来的就给它位置；去做任务、返航、掉线的就当作脱队，剩下的重新排
    ---换位置、补位、归队都是所有人同时出发、同时到，不会撞
    ---有人跟不上，整个编队慢下来等
*/
namespace uav_core
{
struct FleetConfig
{
    FormationShape shape;
    double height = 5.0;       // 没有指定高度时，编队飞多高 m
    double speed = 3.0;        // 编队走多快 m/s
    double shift_speed = 1.5;  // 换位置时最快多少 m/s
    double max_yaw_rate = 0.5; // 编队转弯 rad/s
    double slow_error = 0.6;   // 误差到多少开始减速 m
    double stop_error = 2.0;   // 误差到多少停下来等 m
    double formed_error = 0.5; // 误差小于多少算排好了 m
    double report_age = 1.5;   // 多久没有消息算掉线 s
    double gather_time = 40.0; // 最多等多久 s，到时间没来的不等了
    double tail = 5.0;         // 归队时先到自己位置后面多远 m
    bool close_gap = true;     // 有人脱队时，剩下的重新排；false 就空着他的位置
};

class FleetManager
{
public:
    explicit FleetManager(const FleetConfig& c = FleetConfig()): config(c)
    {
    }

    FleetConfig config;

    // 返回空字符串表示接受，否则是原因
    std::string order(const FleetOrder& o, double now)
    {
        if (!o.pattern.empty() && !Formation::known(o.pattern))
        {
            return "没有这种队形：" + o.pattern;
        }
        if (o.type != FleetOrder::Type::Form && o.type != FleetOrder::Type::Home && phase == FleetPhase::Idle)
        {
            return "还没有编队，先下 FORM";
        }
        if (!o.pattern.empty())
        {
            config.shape.name = o.pattern;
        }
        if (o.spacing > 0.0)
        {
            config.shape.spacing = o.spacing;
        }
        switch (o.type)
        {
            case FleetOrder::Type::Form:
                return form(o, now);
            case FleetOrder::Type::Move:
                return move(o);
            case FleetOrder::Type::Hold:
                paused = true;
                return "";
            case FleetOrder::Type::Resume:
                paused = false;
                return "";
            case FleetOrder::Type::Pattern:
                rearrange();
                return "";
            case FleetOrder::Type::Home:
                return home(o);
        }
        return "不认识的命令";
    }

    void report(const UavReport& r)
    {
        reports[r.id] = r;
        // 已经在回家路上的，不用再催
        if (r.mode == UavMode::Return || r.mode == UavMode::Landing || r.mode == UavMode::Landed)
        {
            going_home.erase(std::remove(going_home.begin(), going_home.end(), r.id), going_home.end());
        }
    }

    FleetReference step(double now, double dt)
    {
        FleetReference out;
        out.stamp = now;
        out.pattern = config.shape.name;
        out.going_home = going_home;
        if (phase == FleetPhase::Idle || phase == FleetPhase::Homing)
        {
            out.phase = phase;
            out.p = center;
            out.yaw = yaw;
            return out;
        }
        update_members(now);
        const double worst = worst_error();
        blend_time += dt;

        // 有人跟不上就慢下来；还没排好就先不走
        double factor = 1.0 - clamp((worst - config.slow_error) / (config.stop_error - config.slow_error), 0.0, 1.0);
        const bool gathering = phase == FleetPhase::Gathering;
        const bool shifting = blend_time < blend_total;
        if (gathering || (phase == FleetPhase::Forming && !under_way))
        {
            factor = 0.0;
        }
        else if (shifting)
        {
            factor *= 0.6;
        }
        if (paused)
        {
            factor = 0.0;
        }
        follower.step(dt, factor);
        center = follower.position();
        turn(dt);

        if (!gathering && !shifting && worst < config.formed_error)
        {
            under_way = true;
            phase = follower.finished() || paused ? FleetPhase::Holding : FleetPhase::Moving;
        }
        else if (!gathering && shifting)
        {
            phase = FleetPhase::Forming;
        }
        else if (phase == FleetPhase::Moving || phase == FleetPhase::Holding)
        {
            phase = follower.finished() || paused ? FleetPhase::Holding : FleetPhase::Moving;
        }

        out.phase = phase;
        out.p = center;
        out.v = follower.velocity();
        out.yaw = yaw;
        out.yaw_rate = yaw_rate;
        out.reached = std::max(0, static_cast<int>(follower.reached()) - 1); // 第一个是出发时的位置
        out.holding = follower.holding();
        out.finished = follower.finished();
        out.worst_error = worst;
        const Vec3 acc = follower.acceleration();
        for (const auto& [id, m] : members)
        {
            FleetSlot s;
            s.id = id;
            s.joining = !m.in;
            const Vec3 offset = rotate_yaw(yaw, m.in ? m.offset(progress()) : m.stage);
            const Vec3 rate = m.in ? rotate_yaw(yaw, m.rate(progress(), blend_total)) : Vec3(Vec3::Zero());
            const Vec3 turning(-yaw_rate * offset.y(), yaw_rate * offset.x(), 0.0);
            s.p = place(m);
            s.v = out.v + turning + rate;
            if (std::isfinite(m.height))
            {
                const double x = m.in ? smooth_step(progress()) : 1.0;
                const double from = center.z() + m.from.z();
                s.v.z() =
                    (1.0 - x) * out.v.z() +
                    (m.in && blend_total > 1e-6 ? (m.height - from) * smooth_step_rate(progress()) / blend_total : 0.0);
            }
            s.a = acc - Vec3(offset.x(), offset.y(), 0.0) * (yaw_rate * yaw_rate);
            s.yaw = wrap_angle(yaw + m.yaw);
            out.slots.push_back(s);
        }
        return out;
    }

    FleetPhase current_phase() const
    {
        return phase;
    }

    // 现在在队里的有几架（不算正在归队的）
    int size() const
    {
        int n = 0;
        for (const auto& [id, m] : members)
        {
            n += m.in ? 1 : 0;
        }
        return n;
    }

private:
    struct Member
    {
        bool in = false;
        Vec3 from = Vec3::Zero();
        Vec3 to = Vec3::Zero();
        Vec3 stage = Vec3::Zero(); // 归队时等着的位置
        double yaw = 0.0;
        double height = nan_value(); // 固定高度的位置

        Vec3 offset(double x) const
        {
            return from + (to - from) * smooth_step(x);
        }

        Vec3 rate(double x, double total) const
        {
            return total > 1e-6 ? Vec3((to - from) * (smooth_step_rate(x) / total)) : Vec3(Vec3::Zero());
        }
    };

    // 这一架现在应该在哪里
    Vec3 place(const Member& m) const
    {
        Vec3 p = center + rotate_yaw(yaw, m.in ? m.offset(progress()) : m.stage);
        if (std::isfinite(m.height))
        {
            const double x = m.in ? smooth_step(progress()) : 1.0;
            p.z() = (1.0 - x) * (center.z() + m.from.z()) + x * m.height;
        }
        return p;
    }

    double progress() const
    {
        return blend_total > 1e-6 ? clamp(blend_time / blend_total, 0.0, 1.0) : 1.0;
    }

    std::vector<int> known() const
    {
        std::vector<int> ids;
        for (const auto& [id, r] : reports)
        {
            ids.push_back(id);
        }
        return ids;
    }

    static bool airborne(UavMode m)
    {
        return m == UavMode::Hold || m == UavMode::Formation || m == UavMode::Rejoin || m == UavMode::Failsafe;
    }

    bool usable(int id, double now) const
    {
        const auto it = reports.find(id);
        return it != reports.end() && now - it->second.stamp < config.report_age && it->second.available;
    }

    Vec3 local(const Vec3& p) const
    {
        return rotate_yaw(-yaw, p - center);
    }

    std::string form(const FleetOrder& o, double now)
    {
        std::vector<int> want = o.uavs.empty() ? known() : o.uavs;
        std::vector<int> ok;
        Vec3 mean = Vec3::Zero();
        for (const int id : want)
        {
            if (usable(id, now))
            {
                ok.push_back(id);
                mean += reports[id].p;
            }
        }
        if (ok.empty())
        {
            return "没有能用的无人机";
        }
        roster = want;
        going_home.clear();
        const bool fresh = phase == FleetPhase::Idle || phase == FleetPhase::Homing || members.empty();
        if (fresh || !o.path.empty())
        {
            Vec3 p = mean / static_cast<double>(ok.size());
            p.z() = config.height;
            if (!o.path.empty())
            {
                p = o.path.front().p;
            }
            PathPoint at;
            at.p = p;
            limits.speed = o.speed > 0.0 ? o.speed : config.speed;
            follower.set({at}, limits);
            center = p;
            yaw = std::isfinite(o.yaw) ? o.yaw : (fresh ? reports[ok.front()].yaw : yaw);
            yaw_goal = yaw;
        }
        members.clear();
        phase = FleetPhase::Gathering;
        gather_start = now;
        under_way = false;
        paused = false;
        blend_time = blend_total = 0.0;
        return "";
    }

    std::string move(const FleetOrder& o)
    {
        if (o.path.empty())
        {
            return "没有给航点";
        }
        std::vector<PathPoint> path;
        PathPoint start;
        start.p = center;
        path.push_back(start);
        path.insert(path.end(), o.path.begin(), o.path.end());
        limits.speed = o.speed > 0.0 ? o.speed : config.speed;
        follower.set(path, limits);
        paused = false;
        return "";
    }

    // 解散，或者只让其中几架回家
    std::string home(const FleetOrder& o)
    {
        going_home = o.uavs.empty() ? known() : o.uavs;
        std::vector<int> stay;
        for (const int id : roster)
        {
            if (std::find(going_home.begin(), going_home.end(), id) == going_home.end())
            {
                stay.push_back(id);
            }
        }
        roster = stay;
        bool changed = false;
        for (const int id : going_home)
        {
            changed = members.erase(id) > 0 || changed;
        }
        if (roster.empty())
        {
            members.clear();
            phase = FleetPhase::Homing;
        }
        else if (changed && config.close_gap && phase != FleetPhase::Gathering)
        {
            rearrange();
        }
        return "";
    }

    // 谁进来了，谁走了
    void update_members(double now)
    {
        bool changed = false;
        for (auto it = members.begin(); it != members.end();)
        {
            if (!usable(it->first, now))
            {
                changed = changed || it->second.in;
                it = members.erase(it);
            }
            else
            {
                ++it;
            }
        }
        if (changed && config.close_gap)
        {
            rearrange();
        }

        if (phase == FleetPhase::Gathering)
        {
            // 没起飞的先给它头顶上的位置，它自己会起飞。都飞起来了，或者等得太久，就开始排
            int up = 0, all = 0;
            for (const int id : roster)
            {
                if (!usable(id, now))
                {
                    continue;
                }
                ++all;
                const UavReport& r = reports[id];
                Member& m = members[id];
                if (airborne(r.mode))
                {
                    ++up;
                }
                else if (!m.in)
                {
                    m.stage = local(Vec3(r.p.x(), r.p.y(), center.z()));
                }
            }
            if (all > 0 && (up == all || (now - gather_start > config.gather_time && up > 0)))
            {
                for (auto& [id, m] : members)
                {
                    if (airborne(reports[id].mode))
                    {
                        m.in = true;
                        m.from = m.to = local(reports[id].p);
                    }
                }
                phase = FleetPhase::Forming;
                rearrange();
            }
            return;
        }

        // 归队：先到自己位置的后面，跟上了再进来
        for (const int id : roster)
        {
            if (!usable(id, now) || !airborne(reports[id].mode))
            {
                continue;
            }
            const auto it = members.find(id);
            if (it == members.end())
            {
                Member m;
                m.in = false;
                members[id] = m;
                plan_stage(id);
                continue;
            }
            if (it->second.in)
            {
                continue;
            }
            const UavReport& r = reports[id];
            const Vec3 want = place(it->second);
            const Vec3 err = r.p + r.v * clamp(now - r.stamp, 0.0, 0.5) - want;
            if (err.norm() < 1.2 && (r.v - follower.velocity()).norm() < 0.8 && blend_time >= blend_total)
            {
                it->second.in = true;
                it->second.from = it->second.to = local(r.p);
                rearrange();
            }
        }
    }

    // 固定高度的位置，换算成现在相对中心的偏移，指派时比较距离用
    std::vector<Vec3> offsets(const std::vector<Slot>& slots) const
    {
        std::vector<Vec3> to;
        for (const auto& s : slots)
        {
            to.push_back(s.offset);
            if (std::isfinite(s.height))
            {
                to.back().z() = s.height - center.z();
            }
        }
        return to;
    }

    Vec3 target(const Member& m) const
    {
        Vec3 t = m.to;
        if (std::isfinite(m.height))
        {
            t.z() = m.height - center.z();
        }
        return t;
    }

    // 假设它已经进来了，它会分到哪个位置；先去那个位置后面
    void plan_stage(int id)
    {
        std::vector<int> ids;
        std::vector<Vec3> from;
        for (const auto& [k, m] : members)
        {
            if (m.in || k == id)
            {
                ids.push_back(k);
                from.push_back(k == id ? local(reports[id].p) : target(m));
            }
        }
        const auto slots = Formation::slots(config.shape, static_cast<int>(ids.size()));
        const std::vector<Vec3> to = offsets(slots);
        const auto who = Formation::assign(from, to);
        for (size_t i = 0; i < ids.size(); ++i)
        {
            if (ids[i] == id)
            {
                members[id].height = slots[who[i]].height;
                members[id].stage = to[who[i]] - Vec3(config.tail, 0.0, 0.0);
                members[id].yaw = slots[who[i]].yaw;
            }
        }
    }

    // 按现在的人数重新排
    void rearrange()
    {
        std::vector<int> ids;
        std::vector<Vec3> from;
        const double x = progress();
        for (const auto& [id, m] : members)
        {
            if (m.in)
            {
                ids.push_back(id);
                Vec3 at = m.offset(x);
                if (std::isfinite(m.height))
                {
                    at.z() = place(m).z() - center.z();
                }
                from.push_back(at);
            }
        }
        const auto slots = Formation::slots(config.shape, static_cast<int>(ids.size()));
        const std::vector<Vec3> to = offsets(slots);
        const auto who = Formation::assign(from, to);
        double far = 0.0;
        for (size_t i = 0; i < ids.size(); ++i)
        {
            Member& m = members[ids[i]];
            m.from = from[i];
            m.to = to[who[i]];
            m.yaw = slots[who[i]].yaw;
            m.height = slots[who[i]].height;
            far = std::max(far, (m.to - m.from).norm());
        }
        blend_time = 0.0;
        blend_total = far < 0.05 ? 0.0 : std::max(1.5, 1.875 * far / config.shift_speed); // 1.875 是平滑曲线的峰值速度
        extent = Formation::extent(slots);
        for (auto& [id, m] : members)
        {
            if (!m.in)
            {
                plan_stage(id);
            }
        }
    }

    double worst_error() const
    {
        double e = 0.0;
        for (const auto& [id, m] : members)
        {
            const auto it = reports.find(id);
            if (m.in && it != reports.end())
            {
                e = std::max(e, (it->second.p - place(m)).norm());
            }
        }
        return e;
    }

    void turn(double dt)
    {
        const double given = follower.goal_yaw();
        if (std::isfinite(given))
        {
            yaw_goal = given;
        }
        else if (std::isfinite(follower.heading()) && !follower.finished())
        {
            yaw_goal = follower.heading();
        }
        const double limit = std::min(config.max_yaw_rate, 1.2 * config.shift_speed / std::max(1.0, extent));
        const double err = wrap_angle(yaw_goal - yaw);
        const double want = clamp(1.2 * err, -limit, limit);
        yaw_rate = clamp(want, yaw_rate - 0.5 * dt, yaw_rate + 0.5 * dt);
        yaw = wrap_angle(yaw + yaw_rate * dt);
    }

    std::map<int, UavReport> reports;
    std::map<int, Member> members;
    std::vector<int> roster;
    std::vector<int> going_home;
    PathFollower follower;
    PathLimits limits;
    FleetPhase phase = FleetPhase::Idle;
    Vec3 center = Vec3::Zero();
    double yaw = 0.0;
    double yaw_goal = 0.0;
    double yaw_rate = 0.0;
    double blend_time = 0.0;
    double blend_total = 0.0;
    double extent = 1.0;
    double gather_start = 0.0;
    bool under_way = false;
    bool paused = false;
};
} // namespace uav_core

#endif // UAV_CORE__FLEET_MANAGER_HPP_
