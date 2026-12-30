#ifndef UAV_CORE__UAV_AGENT_HPP_
#define UAV_CORE__UAV_AGENT_HPP_

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "uav_core/fleet_types.hpp"
#include "uav_core/landing_controller.hpp"
#include "uav_core/safety_filter.hpp"
#include "uav_core/world_map.hpp"

/*
    单机状态机：一架无人机自己的“大脑”，跑在它自己的机载电脑上
    ---平时听编队的；收到任务就自己脱队去做，做完自己归队；电量低、编队断了、标识找不到，自己处理
    ---不管在做什么，发给飞控之前都要过一遍避碰
    ---不依赖 ROS，节点 uav_agent_node 和快速仿真用的是同一份
*/
namespace uav_core
{
struct AgentConfig
{
    int id = 1;
    double radius = 0.4;
    double leg = 0.24;           // 机体原点离脚架底部多高 m
    double takeoff_height = 2.0; // 相对起飞点 m
    double takeoff_speed = 1.0;
    double fly_speed = 3.0;
    double fly_acc = 1.5;
    double catch_speed = 2.5;     // 归队时比编队快多少 m/s
    double return_height = 8.0;   // 返航高度 m，每架错开
    double return_step = 1.5;     // 错开多少 m
    double battery_return = 0.25; // 低于多少自己返航
    double battery_land = 0.10;   // 低于多少就地降落
    double battery_join = 0.35;   // 低于多少不再起飞、不进编队
    double max_yaw_rate = 1.0;
    double odom_age = 0.5;        // 定位多久没有更新算丢了 s
    double reference_age = 0.6;   // 编队目标断多久先悬停 s
    double reference_lost = 20.0; // 断多久自己返航 s
    double gain = 1.2;            // 和飞控的位置环一致 1/s
    double leave_distance = 3.0;  // 脱队时先往外走多远 m
    double route_margin = 0.25;   // 规划路线时，比避碰的安全距离再多留多少 m
    SafetyConfig safety;
    LandingConfig landing;
};

struct AgentCommand
{
    enum class Type : uint8_t
    {
        Takeoff = 1, // 起飞到 height，单独待命
        GoTo = 2,    // 单独飞到一个点
        Hold = 3,    // 停在原地，单独待命
        Join = 4,    // 回到编队（或者愿意进编队）
        Land = 5,    // 降落。pad 空着就是原地，否则落到那个停机坪上
        Home = 6,    // 返航，落到自己的停机坪
        Kill = 7     // 立刻停桨，只在紧急时用
    };
    Type type = Type::Hold;
    Vec3 p = nan_vec();
    double yaw = nan_value();
    double speed = 0.0;
    double height = 0.0;
    std::string pad;
};

// 一段自己飞的任务：一串航点，每个点可以停一会儿
struct AgentTask
{
    std::vector<PathPoint> points;
    double speed = 0.0;
    bool rejoin = false; // 做完以后归队
    bool plan = true;    // 点和点之间有障碍物时自己绕
};

class UavAgent
{
public:
    explicit UavAgent(const AgentConfig& c = AgentConfig()): config(c), safety(c.safety), landing(c.landing)
    {
    }

    AgentConfig config;
    SafetyFilter safety;
    LandingController landing;
    const WorldMap* map = nullptr;

    struct Input
    {
        double now = 0.0;
        Odom odom;
        AutopilotState autopilot;
        const FleetReference* reference = nullptr;
        const std::vector<Neighbor>* neighbors = nullptr;
    };

    struct Output
    {
        bool send = false; // 定位丢了就不发，让飞控自己按失联处理
        Setpoint setpoint;
        UavReport report;
        double closest = 1e9;  // 离最近的邻机还有多远 m
        bool avoiding = false; // 正在避让
    };

    void set_pad(const PadInfo& p)
    {
        pads[p.name] = p;
        if (mode_now == UavMode::Landing)
        {
            landing.update_pad(p);
        }
    }

    void set_home(const std::string& pad_name)
    {
        home_pad = pad_name;
    }

    void observe(const PadObservation& o)
    {
        landing.observe(o);
    }

    // 返回空字符串表示接受，否则是原因
    std::string command(const AgentCommand& c)
    {
        const bool flying = !on_ground();
        switch (c.type)
        {
            case AgentCommand::Type::Takeoff:
                if (flying)
                {
                    return "已经在天上了";
                }
                if (const std::string why = cannot_fly(); !why.empty())
                {
                    return why;
                }
                after_takeoff = UavMode::Hold;
                begin_takeoff(c.height > 0.0 ? c.height : config.takeoff_height);
                return "";
            case AgentCommand::Type::GoTo:
            {
                if (!flying)
                {
                    return "还没起飞";
                }
                AgentTask t;
                PathPoint p;
                p.p = c.p;
                for (int k = 0; k < 3; ++k)
                {
                    p.p[k] = std::isfinite(c.p[k]) ? c.p[k] : odom.p[k];
                }
                p.yaw = c.yaw;
                t.points = {p};
                t.speed = c.speed;
                independent = true;
                return begin_path(t, UavMode::Fly);
            }
            case AgentCommand::Type::Hold:
                if (!flying)
                {
                    return "还没起飞";
                }
                independent = true;
                hold_here();
                return "";
            case AgentCommand::Type::Join:
                independent = false;
                if (flying && mode_now == UavMode::Fly)
                {
                    hold_here();
                }
                return "";
            case AgentCommand::Type::Land:
                if (!flying)
                {
                    return "已经在地上了";
                }
                if (c.pad.empty())
                {
                    land_here();
                    return "";
                }
                if (pads.find(c.pad) == pads.end())
                {
                    return "不认识这个停机坪：" + c.pad;
                }
                independent = true;
                fly_to_pad(c.pad);
                return "";
            case AgentCommand::Type::Home:
                if (!flying)
                {
                    return "已经在地上了";
                }
                begin_return("收到返航命令");
                return "";
            case AgentCommand::Type::Kill:
                killed = true;
                return "";
        }
        return "不认识的命令";
    }

    // 脱队去做一段任务。返回空字符串表示接受
    std::string start_task(const AgentTask& t)
    {
        if (on_ground())
        {
            return "还没起飞";
        }
        if (mode_now == UavMode::Return || mode_now == UavMode::Landing || mode_now == UavMode::Takeoff)
        {
            return std::string("正在") + mode_name(mode_now) + "，不能接任务";
        }
        if (odom_battery() < config.battery_return + 0.03)
        {
            return "电量不够";
        }
        if (t.points.empty())
        {
            return "没有给航点";
        }
        rejoin_after = t.rejoin;
        if (!t.rejoin)
        {
            independent = true;
        }
        return begin_path(t, UavMode::Task);
    }

    // 不做了。原来要归队的照样归队
    void cancel_task()
    {
        if (mode_now == UavMode::Task || mode_now == UavMode::Fly)
        {
            finish_path();
        }
    }

    Output step(const Input& in)
    {
        Output out;
        now = in.now;
        const double dt = clamp(now - last_step, 0.0, 0.2);
        last_step = now;
        odom = in.odom;
        autopilot = in.autopilot;
        const bool located = odom.stamp >= 0.0 && now - odom.stamp < config.odom_age;
        if (!located || !linked())
        {
            if (on_ground())
            {
                mode_now = UavMode::Offline;
            }
            else
            {
                note(located ? "飞控没有回应" : "定位丢了");
            }
            fill_report(out);
            return out;
        }
        if (mode_now == UavMode::Offline)
        {
            change(autopilot.armed && !autopilot.landed ? UavMode::Hold : UavMode::Landed);
            hold_point = odom.p;
            yaw_ref = odom.yaw();
        }
        check_tipped();
        if (killed)
        {
            out.send = true;
            out.setpoint.stamp = now;
            out.setpoint.kill = true;
            if (!autopilot.armed)
            {
                killed = false;
                change(UavMode::Landed);
            }
            fill_report(out);
            return out;
        }

        check_battery();
        listen_to_fleet(in.reference);
        Setpoint sp = act(in.reference, dt);
        sp.stamp = now;
        out.send = true;

        if (mode_now != UavMode::Landed)
        {
            shape_yaw(sp, dt);
            protect(sp, in, out);
        }
        out.setpoint = sp;
        fill_report(out);
        return out;
    }

    UavMode mode() const
    {
        return mode_now;
    }

    // 单独行动，不听编队的
    bool is_independent() const
    {
        return independent;
    }

    // 正在飞的路：到了第几个点，停没停
    size_t path_reached() const
    {
        const size_t k = path.reached();
        size_t given = 0;
        for (const size_t at : task_index)
        {
            given += at < k ? 1 : 0;
        }
        return given;
    }

    bool path_holding() const
    {
        return path.holding();
    }

    double path_remaining() const
    {
        return path.remaining();
    }

    // 上一段任务有没有做完
    bool task_done() const
    {
        return path_result == 1;
    }

    // 正在做什么；停在地上又不能飞的时候，说为什么不能飞
    std::string message() const
    {
        const std::string why = on_ground() ? cannot_fly() : "";
        return why.empty() ? text : why;
    }

private:
    bool on_ground() const
    {
        return mode_now == UavMode::Landed || mode_now == UavMode::Offline;
    }

    // 机身歪了多少：1 是正的，0 是侧躺着
    double upright() const
    {
        return (odom.q * Vec3::UnitZ()).z();
    }

    // 起飞、降落时翻倒了：马上停桨。只在这两个时候管，别的时候歪这么多多半是定位出了错
    void check_tipped()
    {
        const bool tipped =
            autopilot.armed && (mode_now == UavMode::Takeoff || mode_now == UavMode::Landing) && upright() < 0.34;
        tipped_since = tipped ? (tipped_since < 0.0 ? now : tipped_since) : -1.0;
        if (tipped && now - tipped_since > 0.3)
        {
            killed = true;
            note("翻倒了，已经停桨");
        }
    }

    // 飞控还在报状态
    bool linked() const
    {
        return autopilot.stamp >= 0.0 && now - autopilot.stamp < 1.5;
    }

    RoutePlanner router(bool plan = true) const
    {
        RoutePlanner r(plan ? map : nullptr);
        r.extra = config.radius + config.route_margin;
        return r;
    }

    double odom_battery() const
    {
        return autopilot.battery;
    }

    std::string cannot_fly() const
    {
        if (mode_now == UavMode::Offline)
        {
            return linked() && !autopilot.message.empty() ? autopilot.message : "没有定位或者飞控没连上";
        }
        if (!autopilot.ready)
        {
            return autopilot.message.empty() ? "飞控还没准备好" : autopilot.message;
        }
        if (upright() < 0.87)
        {
            return "机身是歪的，先扶正";
        }
        if (autopilot.battery < config.battery_join)
        {
            return "电量太低";
        }
        return "";
    }

    void note(const std::string& s)
    {
        text = s;
    }

    void change(UavMode m)
    {
        mode_now = m;
        mode_since = now;
    }

    void hold_here()
    {
        // 按现在的速度刹得住的地方停
        const double v = odom.v.norm();
        hold_point =
            odom.p + (v > 0.1 ? Vec3(odom.v * (0.5 * v / config.fly_acc / std::max(v, 0.1))) : Vec3(Vec3::Zero()));
        hold_point.z() = std::max(hold_point.z(), odom.p.z() - 0.5);
        change(UavMode::Hold);
    }

    void begin_takeoff(double height)
    {
        ground = odom.p;
        PathPoint a, b;
        a.p = odom.p;
        b.p = odom.p + Vec3(0.0, 0.0, height);
        PathLimits limits;
        limits.speed = config.takeoff_speed;
        limits.acc = 1.0;
        path.set({a, b}, limits);
        yaw_ref = odom.yaw();
        landing_failed = 0;
        change(UavMode::Takeoff);
        note("起飞");
    }

    // 把任务的航点接成一条路，中间有障碍物就绕
    std::string begin_path(const AgentTask& t, UavMode m)
    {
        std::vector<PathPoint> points;
        task_index.clear();
        PathPoint here;
        here.p = odom.p;
        points.push_back(here);
        Vec3 at = odom.p;
        const RoutePlanner planner = router(t.plan);
        if (mode_now == UavMode::Formation && last_slot_ok)
        {
            // 先离开队形往外走一点，不从别人中间穿过去
            Vec3 outward(odom.p.x() - fleet_center.x(), odom.p.y() - fleet_center.y(), 0.0);
            outward = outward.norm() > 0.5 ? Vec3(outward.normalized()) : Vec3(Vec3::UnitZ());
            const Vec3 q = at + outward * config.leave_distance;
            const Vec3 to = t.points.front().p - at;
            if (to.normalized().dot(outward) < 0.5 && (!map || map->clear(at, q, config.radius)))
            {
                PathPoint o;
                o.p = q;
                points.push_back(o);
                at = q;
            }
        }
        for (const auto& p : t.points)
        {
            const auto route = planner.route(at, p.p);
            if (route.empty())
            {
                return "找不到能过去的路";
            }
            for (size_t i = 0; i + 1 < route.size(); ++i)
            {
                PathPoint via;
                via.p = route[i];
                points.push_back(via);
            }
            task_index.push_back(points.size());
            points.push_back(p);
            at = p.p;
        }
        PathLimits limits;
        limits.speed = t.speed > 0.0 ? t.speed : config.fly_speed;
        limits.acc = config.fly_acc;
        path.set(points, limits);
        path_result = 0;
        change(m);
        note(m == UavMode::Task ? "脱队做任务" : "单独飞行");
        return "";
    }

    void finish_path()
    {
        path_result = path.finished() ? 1 : -1;
        if (mode_now == UavMode::Task && rejoin_after)
        {
            rejoin_after = false;
            independent = false;
            hold_here();
            note("任务做完，等着归队");
            return;
        }
        hold_here();
        note("到了，单独待命");
    }

    void begin_return(const std::string& why)
    {
        note("返航：" + why);
        path_result = path_result == 0 ? -1 : path_result;
        const auto it = pads.find(home_pad);
        const Vec3 home = it != pads.end() ? it->second.p : ground;
        const double z = home.z() + config.leg + config.landing.approach_height;
        const double far = std::hypot(home.x() - odom.p.x(), home.y() - odom.p.y());
        std::vector<Vec3> route;
        if (map && map->indoor)
        {
            route = router().route(odom.p, Vec3(home.x(), home.y(), z));
        }
        else if (map && map->weave && far > 6.0)
        {
            // 障碍物上下左右都有，不一定能直着往上升：找一条路到停机坪上空，几架的高度错开
            route = router().route(
                odom.p, Vec3(home.x(), home.y(), home.z() + config.return_height + (config.id - 1) * config.return_step));
            if (!route.empty())
            {
                route.push_back(Vec3(home.x(), home.y(), z));
            }
        }
        if (route.empty())
        {
            // 升到返航高度，平着飞回去；离得很近就不用升
            double high = std::max(odom.p.z(), home.z() + config.return_height + (config.id - 1) * config.return_step);
            high = far < 6.0 ? std::max(odom.p.z(), z) : high;
            if (map)
            {
                // 路上有障碍物就再高一点
                const Vec3 a(odom.p.x(), odom.p.y(), high), b(home.x(), home.y(), high);
                const auto over = router().route(a, b);
                for (const auto& p : over)
                {
                    high = std::max(high, p.z());
                }
            }
            route = {Vec3(odom.p.x(), odom.p.y(), high), Vec3(home.x(), home.y(), high), Vec3(home.x(), home.y(), z)};
        }
        std::vector<PathPoint> points(1);
        points[0].p = odom.p;
        for (const auto& p : route)
        {
            PathPoint w;
            w.p = p;
            points.push_back(w);
        }
        PathLimits limits;
        limits.speed = config.fly_speed;
        limits.acc = config.fly_acc;
        path.set(points, limits);
        landing_pad = it != pads.end() ? home_pad : "";
        change(UavMode::Return);
    }

    void fly_to_pad(const std::string& name)
    {
        const PadInfo& pad = pads[name];
        landing_pad = name;
        const Vec3 above(pad.p.x(), pad.p.y(), pad.p.z() + config.leg + config.landing.approach_height);
        const auto route = router().route(odom.p, above);
        const double far = std::hypot(above.x() - odom.p.x(), above.y() - odom.p.y());
        if (pad.moving || far < 3.0 || route.empty())
        {
            begin_landing(name);
            return;
        }
        std::vector<PathPoint> points(1);
        points[0].p = odom.p;
        for (const auto& p : route)
        {
            PathPoint w;
            w.p = p;
            points.push_back(w);
        }
        PathLimits limits;
        limits.speed = config.fly_speed;
        limits.acc = config.fly_acc;
        path.set(points, limits);
        change(UavMode::Return);
        note("飞往停机坪 " + name);
    }

    void begin_landing(const std::string& name)
    {
        landing_pad = name;
        here_landing = false;
        landing.config = config.landing;
        landing.config.blind_ok = config.landing.blind_ok || landing_failed > 0;
        landing.start(pads[name], now);
        change(UavMode::Landing);
        note("降落到 " + name);
    }

    void land_here()
    {
        here_landing = true;
        hold_point = odom.p;
        change(UavMode::Landing);
        note("原地降落");
    }

    void check_battery()
    {
        if (on_ground() || mode_now == UavMode::Landing)
        {
            return;
        }
        if (autopilot.battery < config.battery_land)
        {
            land_here();
            note("电量快没了，原地降落");
        }
        else if (autopilot.battery < config.battery_return && mode_now != UavMode::Return)
        {
            begin_return("电量低");
        }
    }

    const FleetSlot* my_slot(const FleetReference* ref) const
    {
        if (!ref || now - ref->stamp > config.reference_age)
        {
            return nullptr;
        }
        for (const auto& s : ref->slots)
        {
            if (s.id == config.id)
            {
                return &s;
            }
        }
        return nullptr;
    }

    // 编队让做什么：进来、出去、回家
    void listen_to_fleet(const FleetReference* ref)
    {
        const FleetSlot* slot = my_slot(ref);
        last_slot_ok = slot != nullptr;
        if (ref)
        {
            fleet_center = ref->p;
        }
        if (ref && now - ref->stamp < config.reference_age &&
            std::find(ref->going_home.begin(), ref->going_home.end(), config.id) != ref->going_home.end() &&
            !on_ground() && mode_now != UavMode::Return && mode_now != UavMode::Landing)
        {
            begin_return("编队解散");
            return;
        }
        if (independent)
        {
            return;
        }
        if (slot)
        {
            reference_seen = now;
            if (mode_now == UavMode::Landed && cannot_fly().empty())
            {
                after_takeoff = UavMode::Formation;
                begin_takeoff(config.takeoff_height);
            }
            else if (mode_now == UavMode::Hold || mode_now == UavMode::Failsafe ||
                     (mode_now == UavMode::Formation && slot->joining) ||
                     (mode_now == UavMode::Rejoin && !slot->joining))
            {
                const UavMode m = slot->joining ? UavMode::Rejoin : UavMode::Formation;
                if (m != mode_now)
                {
                    change(m);
                    note(slot->joining ? "归队" : "在编队里");
                    replan_at = -1.0;
                }
            }
            return;
        }
        if (mode_now == UavMode::Formation || mode_now == UavMode::Rejoin)
        {
            const bool stale = !ref || now - ref->stamp > config.reference_age;
            hold_here();
            if (stale)
            {
                change(UavMode::Failsafe);
                note("编队的消息断了，先悬停");
            }
            else
            {
                note("离开编队，悬停");
            }
        }
        else if (mode_now == UavMode::Failsafe && now - reference_seen > config.reference_lost)
        {
            begin_return("编队的消息一直没有恢复");
        }
    }

    Setpoint act(const FleetReference* ref, double dt)
    {
        Setpoint sp;
        sp.arm = true;
        switch (mode_now)
        {
            case UavMode::Offline:
            case UavMode::Landed:
                sp.arm = false;
                return sp;
            case UavMode::Takeoff:
            {
                if (!autopilot.armed || !autopilot.offboard)
                {
                    sp.p = odom.p;
                    sp.v = Vec3::Zero();
                    sp.yaw = yaw_ref;
                    if (now - mode_since > 12.0)
                    {
                        change(UavMode::Landed);
                        note("飞控一直没有解锁");
                    }
                    return sp;
                }
                path.step(dt);
                track_path(sp);
                sp.yaw = yaw_ref;
                if (path.finished() && std::abs(odom.p.z() - path.position().z()) < 0.3)
                {
                    hold_point = path.position();
                    change(UavMode::Hold);
                    note(after_takeoff == UavMode::Formation ? "起飞完成，等着排队形" : "起飞完成，待命");
                }
                return sp;
            }
            case UavMode::Hold:
            case UavMode::Failsafe:
                sp.p = hold_point;
                sp.v = Vec3::Zero();
                sp.yaw = yaw_ref;
                return sp;
            case UavMode::Fly:
            case UavMode::Task:
            {
                // 被避碰推开了就等一等，不让目标跑到前面去
                path.step(dt, 1.0 - clamp(((odom.p - path.position()).norm() - 0.8) / 1.5, 0.0, 1.0), facing());
                track_path(sp);
                aim(sp);
                if (path.finished())
                {
                    finish_path();
                }
                return sp;
            }
            case UavMode::Return:
            {
                path.step(dt, 1.0 - clamp(((odom.p - path.position()).norm() - 0.8) / 1.5, 0.0, 1.0), facing());
                track_path(sp);
                aim(sp);
                if (path.finished() || (!landing_pad.empty() && path.remaining() < 0.5))
                {
                    if (landing_pad.empty())
                    {
                        land_here();
                    }
                    else
                    {
                        begin_landing(landing_pad);
                    }
                }
                return sp;
            }
            case UavMode::Formation:
            {
                const FleetSlot* slot = my_slot(ref);
                if (!slot)
                {
                    sp.p = hold_point;
                    sp.v = Vec3::Zero();
                    return sp;
                }
                const double age = clamp(now - ref->stamp, 0.0, 0.5);
                sp.p = slot->p + slot->v * age;
                sp.v = slot->v;
                sp.a = slot->a;
                sp.yaw = slot->yaw;
                return sp;
            }
            case UavMode::Rejoin:
                return chase_slot(ref);
            case UavMode::Landing:
                return land();
        }
        return sp;
    }

    void track_path(Setpoint& sp) const
    {
        sp.p = path.position();
        sp.v = path.velocity();
        sp.a = path.acceleration();
    }

    void aim(Setpoint& sp)
    {
        const double want = path.goal_yaw();
        if (std::isfinite(want))
        {
            sp.yaw = want;
        }
        else if (std::isfinite(path.heading()) && path.velocity().norm() > 0.5)
        {
            sp.yaw = path.heading();
        }
        else
        {
            sp.yaw = yaw_ref;
        }
    }

    // 追着自己的位置走。直着过不去就先绕
    Setpoint chase_slot(const FleetReference* ref)
    {
        Setpoint sp;
        sp.arm = true;
        const FleetSlot* slot = my_slot(ref);
        if (!slot)
        {
            sp.p = hold_point;
            sp.v = Vec3::Zero();
            sp.yaw = yaw_ref;
            return sp;
        }
        const double age = clamp(now - ref->stamp, 0.0, 0.5);
        Vec3 goal = slot->p + slot->v * age;
        if (now > replan_at)
        {
            const auto route = router().route(odom.p, goal);
            via = route.size() > 1 ? route.front() : nan_vec();
            replan_at = now + 1.0;
        }
        Vec3 v = slot->v;
        if (via.allFinite() && (via - odom.p).norm() > 0.8)
        {
            v = limit_norm(1.0 * (via - odom.p), config.catch_speed);
        }
        else
        {
            if (via.allFinite())
            {
                replan_at = now; // 这个点到了，看看下一段
            }
            v += limit_norm(1.0 * (goal - odom.p), config.catch_speed);
        }
        sp.v = v;
        sp.yaw = slot->yaw;
        return sp;
    }

    Setpoint land()
    {
        Setpoint sp;
        sp.arm = true;
        if (here_landing)
        {
            // 不知道地面多高，低于起飞点上方 2 m 就慢慢降
            const double above = odom.p.z() - ground.z();
            sp.p = Vec3(hold_point.x(), hold_point.y(), nan_value());
            sp.v = Vec3(0.0, 0.0, above > 2.5 ? -1.0 : -0.4);
            sp.yaw = yaw_ref;
            if (autopilot.landed)
            {
                sp.arm = false;
                if (!autopilot.armed)
                {
                    landed();
                }
            }
            return sp;
        }
        const auto it = pads.find(landing_pad);
        if (it != pads.end())
        {
            landing.update_pad(it->second);
        }
        sp = landing.step(now, odom, autopilot, config.leg);
        if (landing.phase() == LandingPhase::Done && !autopilot.armed)
        {
            landed();
        }
        else if (landing.phase() == LandingPhase::Failed)
        {
            ++landing_failed;
            independent = true;
            if (landing_pad != home_pad && pads.find(home_pad) != pads.end())
            {
                begin_return("没能落到 " + landing_pad);
            }
            else if (landing_failed > 1)
            {
                land_here();
                note("找不到标识，原地降落");
            }
            else
            {
                begin_landing(landing_pad); // 自己的停机坪，再试一次，允许按坐标落
            }
        }
        return sp;
    }

    void landed()
    {
        ground = odom.p;
        independent = false;
        change(UavMode::Landed);
        note("已经落地");
    }

    // 机头有没有转到航点要求的朝向：差 2 度以内。有的飞控最后一点转得很慢，差 4.6 度以内的最多再等 1.5 s
    bool facing()
    {
        const double want = path.goal_yaw();
        if (!std::isfinite(want))
        {
            return true;
        }
        if (std::abs(wrap_angle(want - yaw_ref)) >= 0.02)
        {
            turned = now;
            return false;
        }
        const double off = std::abs(wrap_angle(want - odom.yaw()));
        return off < 0.035 || (off < 0.08 && now - turned > 1.5);
    }

    void shape_yaw(Setpoint& sp, double dt)
    {
        if (std::isfinite(sp.yaw))
        {
            const double err = wrap_angle(sp.yaw - yaw_ref);
            const double turn = clamp(err, -config.max_yaw_rate * dt, config.max_yaw_rate * dt);
            yaw_ref = wrap_angle(yaw_ref + turn);
        }
        sp.yaw = yaw_ref;
    }

    // 最后一道：避开邻机、障碍物和边界
    void protect(Setpoint& sp, const Input& in, Output& out)
    {
        static const std::vector<Neighbor> nobody;
        const auto& others = in.neighbors ? *in.neighbors : nobody;
        Vec3 want = Vec3::Zero();
        for (int k = 0; k < 3; ++k)
        {
            want[k] = (std::isfinite(sp.v[k]) ? sp.v[k] : 0.0) +
                      (std::isfinite(sp.p[k]) ? config.gain * (sp.p[k] - odom.p[k]) : 0.0);
        }
        const bool low = mode_now == UavMode::Takeoff || mode_now == UavMode::Landing;
        const auto r = safety.filter(odom, config.radius, want, others, low ? nullptr : map, now);
        out.closest = r.closest;
        const bool last_part = mode_now == UavMode::Landing && !here_landing &&
                               (landing.phase() == LandingPhase::Commit || landing.phase() == LandingPhase::Done);
        if (r.changed && !last_part && !(mode_now == UavMode::Takeoff && !autopilot.armed))
        {
            out.avoiding =
                (r.v - limit_velocity(want, safety.config.max_xy, safety.config.max_up, safety.config.max_down))
                    .norm() > 0.05;
            sp.p = nan_vec();
            sp.a = nan_vec();
            sp.v = r.v;
        }
    }

    void fill_report(Output& out) const
    {
        UavReport& r = out.report;
        r.id = config.id;
        r.stamp = now;
        r.mode = mode_now;
        r.p = odom.p;
        r.v = odom.v;
        r.yaw = odom.yaw();
        r.radius = config.radius;
        r.battery = autopilot.battery;
        const bool can = mode_now == UavMode::Hold || mode_now == UavMode::Formation || mode_now == UavMode::Rejoin ||
                         mode_now == UavMode::Failsafe ||
                         (mode_now == UavMode::Takeoff && after_takeoff == UavMode::Formation) ||
                         (mode_now == UavMode::Landed && cannot_fly().empty());
        r.available = can && !independent && autopilot.battery > config.battery_return + 0.02;
    }

    double now = 0.0;
    double last_step = 0.0;
    Odom odom;
    AutopilotState autopilot;
    UavMode mode_now = UavMode::Offline;
    UavMode after_takeoff = UavMode::Hold;
    double mode_since = 0.0;
    std::string text;

    bool independent = false;
    bool killed = false;
    double tipped_since = -1.0;
    bool rejoin_after = false;
    int path_result = 1; // 0 正在做，1 做完了，-1 没做完
    PathFollower path;
    std::vector<size_t> task_index;
    Vec3 hold_point = Vec3::Zero();
    double yaw_ref = 0.0;
    double turned = 0.0; // 朝向的指令什么时候转到位的
    Vec3 ground = Vec3::Zero();

    Vec3 fleet_center = Vec3::Zero();
    bool last_slot_ok = false;
    double reference_seen = -1.0;
    double replan_at = -1.0;
    Vec3 via = nan_vec();

    std::map<std::string, PadInfo> pads;
    std::string home_pad;
    std::string landing_pad;
    bool here_landing = false;
    int landing_failed = 0;
};
} // namespace uav_core

#endif // UAV_CORE__UAV_AGENT_HPP_
