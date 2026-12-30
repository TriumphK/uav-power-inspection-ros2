import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory
from uav_sites import load_site

"""
    机载识别, 每架一个节点
    ---收到 /uavN/inspect 请求才看图像, 平时不占机载电脑
"""

def nodes(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    name = get("site")
    site = name if os.path.sep in name else os.path.join(get_package_share_directory("uav_sites"), "config", name + ".yaml")
    gimbal = load_site(site).camera["gimbal"]       # 有云台时相机装的位置不一样
    config = os.path.join(get_package_share_directory("uav_perception"), "config", get("model") + ("_gimbal.yaml" if gimbal else ".yaml"))
    first = int(get("first"))
    return [Node(
        package="uav_perception",
        executable="inspector_node.py",
        namespace=f"uav{i}",
        parameters=[config, {"id": i, "site_file": site, "folder": get("folder"), "shots": int(get("shots")),
                             "save_normal": get("save_normal") == "true"}],
        output="screen"
    ) for i in range(first, first + int(get("uavs")))]

def generate_launch_description():
    args = [
        DeclareLaunchArgument(name="uavs", default_value="3", description="几架"),
        DeclareLaunchArgument(name="first", default_value="1", description="从几号开始"),
        DeclareLaunchArgument(name="model", default_value="x500", description="x500 或者 fast250, 相机装的位置不同"),
        DeclareLaunchArgument(name="site", default_value="line_220kv", description="uav_sites/config 里的站点"),
        DeclareLaunchArgument(name="folder", default_value="", description="图片存在哪里, 空着就是 ~/uav_inspection"),
        DeclareLaunchArgument(name="shots", default_value="2", description="每次看几张"),
        DeclareLaunchArgument(name="save_normal", default_value="false", description="true: 正常的也留图"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=nodes)])
