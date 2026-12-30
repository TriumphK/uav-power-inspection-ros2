import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    不用 Gazebo 的快速仿真, 电脑慢、没有显卡也能试编队、脱队、降落
    ---没有画面, 用 RViz 看: ros2 launch uav_fleet fleet_launch.py rviz:=true
"""

def nodes(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    name = get("site")
    site = name if os.path.sep in name else os.path.join(get_package_share_directory("uav_sites"), "config", name + ".yaml")
    return [Node(
        package="uav_simu",
        executable="fast_sim_node",
        parameters=[{"uavs": int(get("uavs")), "model": get("model"), "site_file": site, "speed": float(get("speed")),
                     "wind": float(get("wind")), "platform_motion": get("platform_motion"),
                     "platform_speed": float(get("platform_speed")), "battery": float(get("battery")), "seed": int(get("seed"))}],
        output="screen"
    )]

def generate_launch_description():
    args = [
        DeclareLaunchArgument(name="uavs", default_value="3", description="几架"),
        DeclareLaunchArgument(name="model", default_value="x500", description="x500 或者 fast250"),
        DeclareLaunchArgument(name="site", default_value="line_220kv", description="uav_sites/config 里的站点"),
        DeclareLaunchArgument(name="speed", default_value="1.0", description="比真的时间快多少倍"),
        DeclareLaunchArgument(name="wind", default_value="0.0", description="风速 m/s"),
        DeclareLaunchArgument(name="platform_motion", default_value="still", description="平台怎么走: still, line, circle, eight, wander"),
        DeclareLaunchArgument(name="platform_speed", default_value="0.6", description="平台走多快 m/s"),
        DeclareLaunchArgument(name="battery", default_value="1.0", description="一开始的电量, 0 到 1"),
        DeclareLaunchArgument(name="seed", default_value="1"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=nodes)])
