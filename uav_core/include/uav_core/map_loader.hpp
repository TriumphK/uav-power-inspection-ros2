#ifndef UAV_CORE__MAP_LOADER_HPP_
#define UAV_CORE__MAP_LOADER_HPP_

#include <string>

#include <yaml-cpp/yaml.h>

#include "uav_core/world_map.hpp"

/*
    读 uav_sites 导出的障碍物地图
    ---load_world_map 读文件；parse_world_map 读一段文字，飞行中换地图时用
    ---写得不对时抛 YAML::Exception
    ---只有这个头文件要用 yaml-cpp，别的都不用
*/
namespace uav_core
{
inline WorldMap to_world_map(const YAML::Node& y)
{
    const auto vec = [](const YAML::Node& n, int at = 0)
    { return Vec3(n[at].as<double>(), n[at + 1].as<double>(), n[at + 2].as<double>()); };
    WorldMap m;
    m.indoor = y["indoor"].as<bool>();
    m.weave = y["weave"] && y["weave"].as<bool>();
    m.fence.lo = vec(y["fence"]);
    m.fence.hi = vec(y["fence"], 3);
    m.ceiling = y["ceiling"].as<double>();
    for (const auto& n : y["capsules"])
    {
        Capsule c;
        c.a = vec(n["a"]);
        c.b = vec(n["b"]);
        c.radius = n["r"].as<double>();
        c.keep = n["keep"].as<double>();
        c.name = n["name"].as<std::string>();
        m.capsules.push_back(c);
    }
    for (const auto& n : y["boxes"])
    {
        Box b;
        b.center = vec(n["c"]);
        b.half = vec(n["h"]);
        b.yaw = n["yaw"].as<double>();
        b.keep = n["keep"].as<double>();
        b.name = n["name"].as<std::string>();
        m.boxes.push_back(b);
    }
    return m;
}

inline WorldMap load_world_map(const std::string& path)
{
    return to_world_map(YAML::LoadFile(path));
}

inline WorldMap parse_world_map(const std::string& text)
{
    return to_world_map(YAML::Load(text));
}
} // namespace uav_core

#endif // UAV_CORE__MAP_LOADER_HPP_
