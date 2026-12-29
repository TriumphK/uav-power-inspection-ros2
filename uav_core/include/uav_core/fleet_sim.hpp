#ifndef UAV_CORE__FLEET_SIM_HPP_
#define UAV_CORE__FLEET_SIM_HPP_

#include <deque>
#include <vector>

#include "uav_core/fast_world.hpp"
#include "uav_core/fleet_manager.hpp"
#include "uav_core/uav_agent.hpp"

/*
    把快速仿真、每架的状态机、编队管理接在一起跑，消息有延迟，也会丢
    ---和真的 ROS 2 节点用同一份算法，只是不经过 DDS
*/
namespace uav_core
{
class FleetSim
{
public:
    FastWorld world;
    std::vector<UavAgent> agents;
    FleetManager manager;
    double message_delay = 0.05; // s
    double message_loss = 0.02;
    bool manager_alive = true;
    std::vector<bool> link_ok; // 每架和别人的通信
    double physics_step = 0.004;
    double agent_step = 0.02;

    // 量下来的结果
    double closest = 1e9;    // 两架外廓之间最近多少 m（都在天上时）
    double map_margin = 1e9; // 离障碍物最近时，比安全距离还多多少
    double max_speed = 0.0;

    void add(const Airframe& airframe, const Vec3& p, double yaw, AgentConfig config)
    {
        world.add_uav(airframe, p, yaw);
        config.radius = airframe.radius;
        config.leg = airframe.leg_height;
        agents.push_back(UavAgent(config));
        link_ok.push_back(true);
    }

    void run(double seconds)
    {
        const double until = world.now + seconds;
        while (world.now < until)
        {
            tick();
        }
    }

    // 一直跑到条件成立，返回有没有等到
    template <typename F>
    bool run_until(F done, double limit)
    {
        const double until = world.now + limit;
        while (world.now < until)
        {
            tick();
            if (done())
            {
                return true;
            }
        }
        return false;
    }

    void tick()
    {
        const double now = world.now;
        if (now >= next_agent)
        {
            next_agent = now + agent_step - 1e-9;
            think(now);
        }
        world.step(physics_step);
        watch();
    }

    const FleetReference& reference() const
    {
        return latest;
    }

    const Vec3& truth(size_t i) const
    {
        return world.uavs[i].body.state.p;
    }

    const WorldMap* map = nullptr;

private:
    void think(double now)
    {
        deliver(now);
        if (manager_alive)
        {
            FleetReference ref = manager.step(now, agent_step);
            if (!world.random.chance(message_loss))
            {
                references.push_back({now + message_delay, ref});
            }
        }
        for (size_t i = 0; i < agents.size(); ++i)
        {
            for (const auto& pad : world.pads)
            {
                agents[i].set_pad(pad);
            }
            for (const auto& o : world.observations(i))
            {
                agents[i].observe(o);
            }
            UavAgent::Input in;
            in.now = now;
            in.odom = world.odom(i);
            in.autopilot = world.uavs[i].autopilot.state(now);
            in.reference = latest.stamp >= 0.0 && link_ok[i] ? &latest : nullptr;
            std::vector<Neighbor> others;
            for (const auto& r : heard)
            {
                if (r.id != agents[i].config.id && r.stamp >= 0.0 && r.mode != UavMode::Landed &&
                    r.mode != UavMode::Offline)
                {
                    Neighbor n;
                    n.id = r.id;
                    n.stamp = r.stamp;
                    n.p = r.p;
                    n.v = r.v;
                    n.radius = r.radius;
                    others.push_back(n);
                }
            }
            in.neighbors = &others;
            const auto out = agents[i].step(in);
            if (out.send)
            {
                world.uavs[i].setpoint = out.setpoint;
            }
            if (link_ok[i] && !world.random.chance(message_loss))
            {
                reports.push_back({now + message_delay, out.report});
            }
        }
    }

    void deliver(double now)
    {
        while (!reports.empty() && reports.front().first <= now)
        {
            const UavReport r = reports.front().second;
            reports.pop_front();
            if (manager_alive)
            {
                manager.report(r);
            }
            bool known = false;
            for (auto& h : heard)
            {
                if (h.id == r.id)
                {
                    h = r;
                    known = true;
                }
            }
            if (!known)
            {
                heard.push_back(r);
            }
        }
        while (!references.empty() && references.front().first <= now)
        {
            latest = references.front().second;
            references.pop_front();
        }
    }

    void watch()
    {
        for (size_t i = 0; i < world.uavs.size(); ++i)
        {
            const QuadSim& a = world.uavs[i].body;
            if (a.on_deck())
            {
                continue;
            }
            max_speed = std::max(max_speed, a.state.v.norm());
            if (map)
            {
                map_margin = std::min(map_margin, map->margin(a.state.p) - a.frame.radius);
            }
            for (size_t j = 0; j < i; ++j)
            {
                const QuadSim& b = world.uavs[j].body;
                if (!b.on_deck())
                {
                    closest = std::min(closest, (a.state.p - b.state.p).norm() - a.frame.radius - b.frame.radius);
                }
            }
        }
    }

    double next_agent = 0.0;
    std::deque<std::pair<double, UavReport>> reports;
    std::deque<std::pair<double, FleetReference>> references;
    std::vector<UavReport> heard;
    FleetReference latest;
};
} // namespace uav_core

#endif // UAV_CORE__FLEET_SIM_HPP_
