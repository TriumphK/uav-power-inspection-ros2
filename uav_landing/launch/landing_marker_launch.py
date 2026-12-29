import os
from launch import LaunchDescription
from launch_ros.actions import Node
# 参数声明与获取
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    认停机坪的标识，每架一个节点
    ---只有正在降落时才看图像，平时不占机载电脑
"""

def nodes(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    name = get("site")
    site = name if os.path.sep in name else os.path.join(get_package_share_directory("uav_sites"), "config", name + ".yaml")
    config = os.path.join(get_package_share_directory("uav_landing"), "config", get("model") + ".yaml")
    first = int(get("first"))
    return [Node(
        package="uav_landing",
        executable="landing_marker_node",
        namespace=f"uav{i}",
        parameters=[config, {"id": i, "site_file": site, "always": get("always") == "true", "publish_image": get("publish_image") == "true",
                             "use_sim_time": get("use_sim_time") == "true"}],
        output="screen"
    ) for i in range(first, first + int(get("uavs")))]

def generate_launch_description():
    args = [
        DeclareLaunchArgument(name="uavs", default_value="3", description="几架"),
        DeclareLaunchArgument(name="first", default_value="1", description="从几号开始"),
        DeclareLaunchArgument(name="model", default_value="x500", description="x500 或者 fast250, 相机装的位置不同"),
        DeclareLaunchArgument(name="site", default_value="line_220kv", description="uav_sites/config 里的站点, 标识的边长从里面读"),
        DeclareLaunchArgument(name="always", default_value="false", description="true: 不降落时也一直看"),
        DeclareLaunchArgument(name="publish_image", default_value="false", description="true: 发布画上标识中心的图像 down/marked"),
        DeclareLaunchArgument(name="use_sim_time", default_value="true"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=nodes)])
