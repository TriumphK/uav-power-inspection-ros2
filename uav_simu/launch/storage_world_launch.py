import os
from launch import LaunchDescription
# 参数声明与获取
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
# 文件包含相关
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能包下share目录路径
from ament_index_python.packages import get_package_share_directory

"""
    储能站: 两排十二个电池舱, 三台变流升压一体舱, 有一个舱在冒烟, 还有停了的液冷机组、没关好的门、站着的人
    ---前面的可见光相机、热像仪装在会俯仰的云台上。烟往下风侧飘, 开了风 (wind, wind_yaw) 就跟着风走
    ---别的参数 (wind, battery, camera_rate 等) 见 gz_world_launch.py, 可以直接写在命令行里
"""

def generate_launch_description():
    args = [
        DeclareLaunchArgument(name="uavs", default_value="3", description="几架, 1 到 5"),
        DeclareLaunchArgument(name="scene", default_value="storage_station_scene", description="站里现在是什么情况: storage_station_scene 有一个舱在冒烟, storage_station_quiet_scene 没有舱冒烟"),
        DeclareLaunchArgument(name="model", default_value="x500", description="要云台, 只能用 x500"),
        DeclareLaunchArgument(name="flight", default_value="gz", description="gz: 内置飞控, px4: PX4"),
        DeclareLaunchArgument(name="gui", default_value="true", description="false 时只开服务端, 不显示界面"),
        DeclareLaunchArgument(name="platform_motion", default_value="still", description="平台怎么走: still, line, circle, eight, wander, external"),
        DeclareLaunchArgument(name="platform_speed", default_value="0.6", description="平台走多快 m/s"),
        DeclareLaunchArgument(name="platform_size", default_value="3.0", description="平台走的半径 m，来回走时是离起点最远多少"),
        DeclareLaunchArgument(name="camera_rate", default_value="4", description="前视相机和热像仪每秒几帧, 电脑慢就调小"),
    ]
    world = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("uav_simu"), "launch", "gz_world_launch.py")
        ),
        launch_arguments=[("site", "storage_station")] + [(a.name, LaunchConfiguration(a.name)) for a in args]
    )
    return LaunchDescription(args + [world])
