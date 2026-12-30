#ifndef UAV_CORE__FLEET_TYPES_HPP_
#define UAV_CORE__FLEET_TYPES_HPP_

#include <string>
#include <vector>

#include "uav_core/path_follower.hpp"
#include "uav_core/types.hpp"

/*
    编队管理和单机之间互相发的内容，对应 uav_interfaces 里的 UavState、FormationReference
*/
namespace uav_core
{
// 单机状态机的状态，数值和 UavState.msg 一致
enum class UavMode : uint8_t
{
    Offline = 0,   // 没有定位或者飞控没连上
    Landed = 1,    // 停在地上，已上锁
    Takeoff = 2,   // 起飞
    Hold = 3,      // 悬停待命
    Fly = 4,       // 单独飞行，由人或者别的程序指挥
    Formation = 5, // 在编队里
    Task = 6,      // 脱队做任务
    Rejoin = 7,    // 归队
    Return = 8,    // 返航
    Landing = 9,   // 降落
    Failsafe = 10  // 出了问题，正在按备用办法处理
};

inline const char* mode_name(UavMode m)
{
    static const char* names[] = {"OFFLINE", "LANDED", "TAKEOFF", "HOLD",    "FLY",     "FORMATION",
                                  "TASK",    "REJOIN", "RETURN",  "LANDING", "FAILSAFE"};
    return names[static_cast<int>(m)];
}

// 每架无人机不停地报告自己的情况，邻机避碰、编队管理都用它
struct UavReport
{
    int id = 0;
    double stamp = -1.0;
    UavMode mode = UavMode::Offline;
    Vec3 p = Vec3::Zero();
    Vec3 v = Vec3::Zero();
    double yaw = 0.0;
    double radius = 0.4;
    double battery = 1.0;
    bool available = false; // 愿意进编队
};

// 编队管理给每架算好的目标
struct FleetSlot
{
    int id = 0;
    bool joining = false; // 还没进队，先到队尾后面等着
    Vec3 p = Vec3::Zero();
    Vec3 v = Vec3::Zero();
    Vec3 a = Vec3::Zero();
    double yaw = 0.0;
};

// 编队的阶段，数值和 FormationReference.msg 一致
enum class FleetPhase : uint8_t
{
    Idle = 0,      // 没有编队
    Gathering = 1, // 等人到齐
    Forming = 2,   // 正在排队形
    Holding = 3,   // 排好了，停着
    Moving = 4,    // 排好了，在走
    Homing = 5     // 解散，各自回家
};

struct FleetReference
{
    double stamp = -1.0;
    FleetPhase phase = FleetPhase::Idle;
    std::string pattern;
    Vec3 p = Vec3::Zero();
    Vec3 v = Vec3::Zero();
    double yaw = 0.0;
    double yaw_rate = 0.0;
    std::vector<FleetSlot> slots;
    std::vector<int> going_home; // 让这几架返航
    int reached = 0;             // 已经到了几个航点
    bool holding = false;        // 正停在航点上
    bool finished = true;        // 路走完了
    double worst_error = 0.0;    // 队形误差最大的一架差多少 m
};

struct FleetOrder
{
    enum class Type : uint8_t
    {
        Form = 1,    // 排队形，没起飞的会起飞
        Move = 2,    // 沿一串航点走
        Hold = 3,    // 停下
        Resume = 4,  // 接着走
        Pattern = 5, // 换队形
        Home = 6     // 解散，各自回停机坪
    };
    Type type = Type::Hold;
    std::vector<int> uavs; // 空着就是所有连上的
    std::string pattern;   // 空着就不变
    double spacing = 0.0;  // 0 就不变
    std::vector<PathPoint> path;
    double speed = 0.0;
    double yaw = nan_value();
};
} // namespace uav_core

#endif // UAV_CORE__FLEET_TYPES_HPP_
