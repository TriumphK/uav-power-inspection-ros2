import os
import tempfile
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory
from uav_sites import load_site

"""
    编队：每架一个 uav_agent_node，再加一个 fleet_manager_node
    ---仿真（或者真机的飞控接口）要另外启动
    ---真机上每架只启动自己的：uavs:=1 first:=几号，manager:=false；编队管理在地面站或者其中一架上启动
"""

def site_path(name):
    if os.path.sep in name:
        return name
    return os.path.join(get_package_share_directory("uav_sites"), "config", name if name.endswith(".yaml") else name + ".yaml")

def nodes(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    share = get_package_share_directory("uav_fleet")
    site_file = site_path(get("site"))
    site = load_site(site_file)
    # 障碍物地图由站点配置算出来
    map_file = os.path.join(tempfile.mkdtemp(prefix="uav_map_"), "map.yaml")
    site.map().save(map_file)
    sim_time = {"use_sim_time": get("use_sim_time") == "true"}
    first, count = int(get("first")), int(get("uavs"))

    out = []
    for i in range(first, first + count):
        out.append(Node(
            package="uav_fleet",
            executable="uav_agent_node",
            namespace=f"uav{i}",
            parameters=[os.path.join(share, "config", get("model") + ".yaml"), sim_time,
                        {"id": i, "site_file": site_file, "map_file": map_file if get("avoid") == "true" else "",
                         "landing.policy_file": get("landing_policy")}],
            output="screen"
        ))
    if get("manager") == "true":
        fleet = {"map_file": map_file}
        if hasattr(site, "standoff"):
            # 环抱队形的尺寸跟着线路走
            fleet.update({"bracket.side": site.standoff, "bracket.gap": site.level_gap(),
                          "bracket.top": float(site.tower_shape["height"]) + site.keep_live + 4.0,
                          "bracket.look": site.look()})
        else:
            fleet.update({"height": site.height, "spacing": 1.2, "speed": 0.8, "shift_speed": 0.6, "tail": 1.0})
        out.append(Node(
            package="uav_fleet",
            executable="fleet_manager_node",
            parameters=[os.path.join(share, "config", "fleet.yaml"), sim_time, fleet],
            output="screen"
        ))
    return out

def generate_launch_description():
    uavs = DeclareLaunchArgument(name="uavs", default_value="3", description="几架")
    first = DeclareLaunchArgument(name="first", default_value="1", description="从几号开始, 真机上每架只启动自己的")
    model = DeclareLaunchArgument(name="model", default_value="x500", description="x500 或者 fast250")
    site = DeclareLaunchArgument(name="site", default_value="line_220kv", description="uav_sites/config 里的站点, 或者自己的配置文件的路径")
    avoid = DeclareLaunchArgument(name="avoid", default_value="true", description="避开站点里的障碍物")
    manager = DeclareLaunchArgument(name="manager", default_value="true", description="是否启动编队管理")
    landing_policy = DeclareLaunchArgument(name="landing_policy", default_value="", description="降落用的网络文件, 空着就用规则法")
    use_sim_time = DeclareLaunchArgument(name="use_sim_time", default_value="true")
    rviz = DeclareLaunchArgument(name="rviz", default_value="false")

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(get_package_share_directory("uav_fleet"), "rviz", "fleet.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen"
    )

    ld = LaunchDescription([uavs, first, model, site, avoid, manager, landing_policy, use_sim_time, rviz,
                            OpaqueFunction(function=nodes), rviz_node])

    return ld
