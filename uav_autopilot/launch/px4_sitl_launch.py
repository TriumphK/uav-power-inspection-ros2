import os
import shutil
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_prefix, get_package_share_directory

"""
    PX4 软件在环: 每架一个 PX4, 一个 Micro XRCE-DDS Agent, 每架一个 px4_autopilot_node
    ---Gazebo 和无人机模型由 uav_simu 启动, PX4 按名字接上去; 一般不单独用, 仿真的 launch 加上 flight:=px4 就会包含它
    ---PX4、Agent、px4_msgs 怎么装见 doc/px4_sitl_launch.md
"""

def check(px4, agent):
    how = "怎么装见 uav_autopilot/doc/px4_sitl_launch.md"
    if not os.path.exists(os.path.join(get_package_prefix("uav_autopilot"), "lib", "uav_autopilot", "px4_autopilot_node")):
        raise RuntimeError("没有编译 px4_autopilot_node。先把 px4_msgs 放进工作空间，再重新编译 uav_autopilot，" + how)
    for program in (px4, agent):
        if shutil.which(program) is None:
            raise RuntimeError(f"没有找到程序 {program}，" + how)

def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    check(get("px4"), get("agent"))
    uavs = int(get("uavs"))
    with open(os.path.join(get_package_share_directory("uav_autopilot"), "config", "px4_" + get("model") + ".yaml"), encoding="utf-8") as f:
        config = yaml.safe_load(f)
    params = dict(config["params"])
    if get("indoor") == "true":
        params.update(config["indoor"])
    starts = [[float(v) for v in p.split(",")] for p in get("start").split(";") if p]
    if len(starts) < uavs:
        raise RuntimeError("start 要给每一架的起点, 例如 0,-4,0.26;0,0,0.26;0,4,0.26")

    # 位置怎么对到 map 上: 室内用外面给的位置, 室外按 map 原点的经纬度, 都没有就按起点校准
    place = {}
    if get("indoor") == "true":
        place["external_position"] = True
    elif get("origin"):
        place["map_origin"] = [float(v) for v in get("origin").split(",")]

    out = [ExecuteProcess(
        cmd=[get("agent"), "udp4", "-p", "8888"],
        name="xrce_agent",
        output="log"
    )]
    for i in range(1, uavs + 1):
        env = {
            "PX4_SYS_AUTOSTART": str(config["airframe"]),
            "PX4_GZ_STANDALONE": "1",
            "PX4_GZ_WORLD": get("world"),
            "PX4_GZ_MODEL_NAME": f"uav{i}",
            "PX4_UXRCE_DDS_NS": f"uav{i}"
        }
        env.update({f"PX4_PARAM_{k}": str(v) for k, v in params.items()})
        # 错开几秒, 一起启动时电脑太忙
        out.append(TimerAction(period=4.0 + 2.0 * i, actions=[ExecuteProcess(
            cmd=[get("px4"), "-i", str(i), "-d"],
            name=f"px4_{i}",
            additional_env=env,
            output="screen"
        )]))
        out.append(Node(
            package="uav_autopilot",
            executable="px4_autopilot_node",
            namespace=f"uav{i}",
            parameters=[{"name": f"uav{i}", "px4_namespace": f"/uav{i}", "system_id": i + 1, "start_position": starts[i - 1], "use_sim_time": True}, place],
            output="screen"
        ))
    return out

def generate_launch_description():
    args = [
        DeclareLaunchArgument(name="uavs", default_value="1", description="几架"),
        DeclareLaunchArgument(name="model", default_value="x500", description="x500 或者 fast250, 参数在 config/px4_*.yaml"),
        DeclareLaunchArgument(name="start", default_value="0,0,0.26", description="每架一开始在哪里, x,y,z, 几架用分号隔开"),
        DeclareLaunchArgument(name="origin", default_value="", description="map 原点的纬度,经度,海拔, 空着就按 start 校准"),
        DeclareLaunchArgument(name="indoor", default_value="false", description="true: 没有卫星, 用外面给的位置"),
        DeclareLaunchArgument(name="world", default_value="inspection", description="Gazebo 场景的名字"),
        DeclareLaunchArgument(name="px4", default_value="px4-gazebo", description="PX4 的程序, 自己编译的填完整路径"),
        DeclareLaunchArgument(name="agent", default_value="MicroXRCEAgent", description="Micro XRCE-DDS Agent 的程序"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
