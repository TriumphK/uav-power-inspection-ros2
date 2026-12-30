import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    光伏电站: 几架并排一趟一趟地扫, 边飞边看组件的温度, 有问题的分头抵近再看, 看完返航
    ---先启动仿真: ros2 launch uav_simu solar_world_launch.py uavs:=3
"""

def include(package, name, arguments):
    return IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory(package), "launch", name)
        ),
        launch_arguments=arguments
    )

def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    name = get("site")
    site = name if os.path.sep in name else os.path.join(get_package_share_directory("uav_sites"), "config", name + ".yaml")
    common = [(k, get(k)) for k in ("uavs", "model", "site", "use_sim_time")]
    out = [
        # 单机状态机、编队
        include("uav_fleet", "fleet_launch.py", common + [("manager", "true"), ("landing_policy", get("landing_policy")), ("rviz", get("rviz"))]),
        # 认停机坪的标识
        include("uav_landing", "landing_marker_launch.py", common),
        # 机载识别
        include("uav_perception", "inspector_launch.py", [(k, v) for k, v in common if k != "use_sim_time"] + [("folder", get("folder"))]),
    ]
    if get("start") == "true":
        out.append(Node(
            package="uav_inspection",
            executable="solar_inspection.py",
            parameters=[{"uavs": int(get("uavs")), "site_file": site, "folder": get("folder"), "use_sim_time": get("use_sim_time") == "true",
                         "irradiance": float(get("irradiance")), "speed": float(get("speed")), "close_look": get("close_look") == "true"}],
            output="screen"
        ))
    return out

def generate_launch_description():
    args = [
        DeclareLaunchArgument(name="uavs", default_value="3", description="几架, 1 到 5, 和仿真里的一样"),
        DeclareLaunchArgument(name="model", default_value="x500", description="要云台, 只能用 x500"),
        DeclareLaunchArgument(name="site", default_value="solar_farm", description="uav_sites/config 里的站点, 或者自己的配置文件的路径"),
        DeclareLaunchArgument(name="irradiance", default_value="850.0", description="现在的辐照 W/m2, 用场站自己的气象仪"),
        DeclareLaunchArgument(name="speed", default_value="3.0", description="扫描时飞多快 m/s"),
        DeclareLaunchArgument(name="close_look", default_value="true", description="有问题的抵近再看"),
        DeclareLaunchArgument(name="folder", default_value="", description="报告和图片存在哪里, 空着就在 ~/uav_inspection 下面新建一个"),
        DeclareLaunchArgument(name="landing_policy", default_value="", description="降落用的网络文件, 空着就用规则法"),
        DeclareLaunchArgument(name="start", default_value="true", description="false: 只启动飞行、降落、识别, 不开始巡检"),
        DeclareLaunchArgument(name="use_sim_time", default_value="true"),
        DeclareLaunchArgument(name="rviz", default_value="false"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
