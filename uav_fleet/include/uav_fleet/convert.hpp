#ifndef UAV_FLEET__CONVERT_HPP_
#define UAV_FLEET__CONVERT_HPP_

#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "uav_autopilot/convert.hpp"
#include "uav_core/fleet_types.hpp"
#include "uav_core/landing_pad.hpp"
#include "uav_interfaces/msg/formation_reference.hpp"
#include "uav_interfaces/msg/landing_pad.hpp"
#include "uav_interfaces/msg/pad_detection.hpp"
#include "uav_interfaces/msg/uav_state.hpp"
#include "uav_interfaces/msg/waypoint.hpp"

/*
    编队用的消息和 uav_core 里的结构互相换算
*/
namespace uav_fleet
{
using uav_autopilot::from_vec;
using uav_autopilot::to_seconds;
using uav_autopilot::to_stamp;
using uav_autopilot::to_vec;

inline uav_core::UavReport to_report(const uav_interfaces::msg::UavState& m)
{
    uav_core::UavReport r;
    r.id = m.id;
    r.stamp = to_seconds(m.header.stamp);
    r.mode = static_cast<uav_core::UavMode>(std::min<uint8_t>(m.mode, 10));
    r.p = to_vec(m.position);
    r.v = to_vec(m.velocity);
    r.yaw = m.yaw;
    r.radius = m.radius;
    r.battery = m.battery;
    r.available = m.available;
    return r;
}

inline uav_interfaces::msg::UavState from_report(const uav_core::UavReport& r)
{
    uav_interfaces::msg::UavState m;
    m.header.stamp = to_stamp(r.stamp);
    m.header.frame_id = "map";
    m.id = static_cast<uint8_t>(r.id);
    m.mode = static_cast<uint8_t>(r.mode);
    m.mode_name = uav_core::mode_name(r.mode);
    from_vec(r.p, m.position);
    from_vec(r.v, m.velocity);
    m.yaw = static_cast<float>(r.yaw);
    m.radius = static_cast<float>(r.radius);
    m.battery = static_cast<float>(r.battery);
    m.available = r.available;
    return m;
}

inline uav_core::FleetReference to_reference(const uav_interfaces::msg::FormationReference& m)
{
    uav_core::FleetReference r;
    r.stamp = to_seconds(m.header.stamp);
    r.phase = static_cast<uav_core::FleetPhase>(std::min<uint8_t>(m.phase, 5));
    r.pattern = m.pattern;
    r.p = to_vec(m.position);
    r.v = to_vec(m.velocity);
    r.yaw = m.yaw;
    r.yaw_rate = m.yaw_rate;
    for (const auto& k : m.slots)
    {
        uav_core::FleetSlot s;
        s.id = k.id;
        s.joining = k.joining;
        s.p = to_vec(k.position);
        s.v = to_vec(k.velocity);
        s.a = to_vec(k.acceleration);
        s.yaw = k.yaw;
        r.slots.push_back(s);
    }
    r.going_home.assign(m.going_home.begin(), m.going_home.end());
    r.reached = m.reached;
    r.holding = m.waiting;
    r.finished = m.finished;
    r.worst_error = m.worst_error;
    return r;
}

inline uav_interfaces::msg::FormationReference from_reference(const uav_core::FleetReference& r)
{
    uav_interfaces::msg::FormationReference m;
    m.header.stamp = to_stamp(r.stamp);
    m.header.frame_id = "map";
    m.phase = static_cast<uint8_t>(r.phase);
    m.pattern = r.pattern;
    from_vec(r.p, m.position);
    from_vec(r.v, m.velocity);
    m.yaw = static_cast<float>(r.yaw);
    m.yaw_rate = static_cast<float>(r.yaw_rate);
    for (const auto& s : r.slots)
    {
        uav_interfaces::msg::FormationSlot k;
        k.id = static_cast<uint8_t>(s.id);
        k.joining = s.joining;
        from_vec(s.p, k.position);
        from_vec(s.v, k.velocity);
        from_vec(s.a, k.acceleration);
        k.yaw = static_cast<float>(s.yaw);
        m.slots.push_back(k);
    }
    for (const int id : r.going_home)
    {
        m.going_home.push_back(static_cast<uint8_t>(id));
    }
    m.reached = r.reached;
    m.waiting = r.holding;
    m.finished = r.finished;
    m.worst_error = static_cast<float>(r.worst_error);
    return m;
}

inline uav_core::PathPoint to_point(const uav_interfaces::msg::Waypoint& m)
{
    uav_core::PathPoint p;
    p.p = to_vec(m.position);
    p.yaw = m.yaw;
    p.hold = std::max(0.0F, m.hold);
    return p;
}

inline uav_core::PadInfo to_pad(const uav_interfaces::msg::LandingPad& m)
{
    uav_core::PadInfo p;
    p.name = m.name;
    p.id = m.id;
    p.moving = m.moving;
    p.p = to_vec(m.position);
    p.v = to_vec(m.velocity);
    p.yaw = m.yaw;
    p.stamp = to_seconds(m.header.stamp);
    p.size = m.size;
    return p;
}

inline uav_core::PadObservation to_observation(const uav_interfaces::msg::PadDetection& m)
{
    uav_core::PadObservation o;
    o.stamp = to_seconds(m.header.stamp);
    o.id = m.id;
    o.p = to_vec(m.position);
    o.yaw = m.yaw;
    o.sigma = m.sigma;
    o.tags = m.tags;
    return o;
}

// 站点配置（uav_sites/config）里的停机坪
inline std::vector<uav_core::PadInfo> load_pads(const std::string& path)
{
    std::vector<uav_core::PadInfo> out;
    const YAML::Node y = YAML::LoadFile(path);
    for (const auto& n : y["pads"])
    {
        uav_core::PadInfo p;
        p.name = n["name"].as<std::string>();
        p.id = n["id"].as<int>();
        p.p =
            uav_core::Vec3(n["position"][0].as<double>(), n["position"][1].as<double>(), n["position"][2].as<double>());
        p.yaw = n["yaw"] ? n["yaw"].as<double>() * uav_core::kPi / 180.0 : 0.0;
        p.size = n["size"] ? n["size"].as<double>() : 1.0;
        p.moving = n["moving"] && n["moving"].as<bool>();
        out.push_back(p);
    }
    return out;
}
} // namespace uav_fleet

#endif // UAV_FLEET__CONVERT_HPP_
