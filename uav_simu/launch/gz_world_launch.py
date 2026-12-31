import os
import tempfile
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
from uav_simu.gz_setup import drone_model, find_file, place_on_pads, write_bridges
from uav_simu.world_maker import ORIGIN, make_world
from uav_sites import load_site

"""
    Gazebo 场景共用的启动文件: 由站点配置生成场景, 启动 Gazebo, 桥接话题, 接上飞控
    ---同一个目录里的 *_world_launch.py 用不同的站点包含它
    ---前面的相机要不要装在云台上、看多宽、要不要长焦, 由站点决定, 也可以自己写 gimbal, front_fov
    ---flight:=gz 用内置飞控, 不用装别的; flight:=px4 用 PX4, 要先装好, 见 uav_autopilot/doc/px4_sitl_launch.md
"""

def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    share = get_package_share_directory("uav_simu")
    uavs, model, flight = int(get("uavs")), get("model"), get("flight")
    if flight not in ("gz", "px4"):
        raise RuntimeError("flight 要写 gz 或者 px4")
    site = load_site(find_file("uav_sites", "config", get("site")))
    folder = get("folder") or tempfile.mkdtemp(prefix="uav_world_")
    gimbal = site.camera["gimbal"] if get("gimbal") == "" else get("gimbal") == "true"
    if gimbal and model != "x500":
        raise RuntimeError("只有 x500 能装云台")
    zoom_fov = float(site.camera.get("zoom_fov", 0.0)) if gimbal else 0.0      # 云台上要不要再装一个长焦

    # 场景: 无人机停在自己的停机坪上
    places = place_on_pads(site, uavs, model)
    drones = [drone_model(model, f"uav{i + 1}", p, flight, battery=get("battery"), battery_faster=get("battery_faster"),
                          gps="true" if flight == "px4" else "false", altitude=ORIGIN[2], camera_rate=get("camera_rate"), down_rate=get("down_rate"),
                          gimbal="true" if gimbal else "false", front_fov=get("front_fov") or site.camera["front_fov"], zoom_fov=zoom_fov)
              for i, p in enumerate(places)]
    world, camera_pose = make_world(site, find_file("uav_simu", "config", get("scene")), folder, os.path.join(share, "meshes"), drones,
                                    wind=float(get("wind")), wind_yaw=float(get("wind_yaw")), px4=flight == "px4",
                                    shadows=get("shadows") == "true")
    with open(os.path.join(share, "config", "gui.config"), encoding="utf-8") as f:
        gui = f.read().replace("CAMERA_POSE", get("camera_pose") or camera_pose)
    gui_file = os.path.join(folder, "gui.config")
    with open(gui_file, "w", encoding="utf-8") as f:
        f.write(gui)
    print(f"场景在 {folder}")

    # gazebo
    show = f" --gui-config {gui_file}" if get("gui").lower() == "true" else " -s --headless-rendering"
    out = [IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            launch_file_path=os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments=[("gz_args", f"{world} -r -v 2{show}"), ("on_exit_shutdown", "true")]
    )]

    # gazebo <-> ros2
    platforms = [p for p in site.pads if p.moving]
    main, cameras = write_bridges(folder, uavs, [p.name for p in platforms], flight, gimbal, zoom_fov > 0.0)
    for name, config in [("gz_bridge", main)] + [(f"camera_bridge_{i + 1}", c) for i, c in enumerate(cameras)]:
        out.append(Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name=name,
            parameters=[{"config_file": config, "use_sim_time": True}],
            output="screen"
        ))

    # 飞控
    if flight == "gz":
        for i in range(1, uavs + 1):
            out.append(Node(
                package="uav_autopilot",
                executable="gz_autopilot_node",
                namespace=f"uav{i}",
                parameters=[{"name": f"uav{i}", "position_noise": float(get("position_noise")), "use_sim_time": True}],
                output="screen"
            ))
    else:
        out.append(IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                launch_file_path=os.path.join(get_package_share_directory("uav_autopilot"), "launch", "px4_sitl_launch.py")
            ),
            launch_arguments=[("uavs", str(uavs)), ("model", model), ("start", ";".join(",".join(f"{v:.4f}" for v in p[:3]) for p in places)),
                              ("origin", ",".join(str(v) for v in ORIGIN)), ("indoor", "true" if site.indoor else "false")]
        ))

    # 顶上带停机坪的机器人
    for p in platforms:
        out.append(Node(
            package="uav_simu",
            executable="platform_node",
            namespace=p.name,
            parameters=[{"pad_name": p.name, "pad_id": p.id, "pad_size": p.size, "pad_height": p.position[2], "motion": get("platform_motion"),
                         "speed": float(get("platform_speed")), "size": float(get("platform_size")), "use_sim_time": True}],
            output="screen"
        ))
    return out

def generate_launch_description():
    args = [
        DeclareLaunchArgument(name="site", default_value="line_220kv", description="uav_sites/config 里的站点, 或者自己的配置文件的路径"),
        DeclareLaunchArgument(name="scene", default_value="line_220kv_scene", description="场景里放哪些缺陷, config 里的 *_scene.yaml"),
        DeclareLaunchArgument(name="uavs", default_value="3", description="几架"),
        DeclareLaunchArgument(name="model", default_value="x500", description="x500 或者 fast250"),
        DeclareLaunchArgument(name="flight", default_value="gz", description="gz: 内置飞控, px4: PX4"),
        DeclareLaunchArgument(name="gui", default_value="true", description="false 时只开服务端, 不显示界面"),
        DeclareLaunchArgument(name="wind", default_value="0.0", description="风速 m/s"),
        DeclareLaunchArgument(name="wind_yaw", default_value="1.57", description="风往哪边吹 rad"),
        DeclareLaunchArgument(name="battery", default_value="1.0", description="一开始的电量, 0 到 1, 只有内置飞控用"),
        DeclareLaunchArgument(name="battery_faster", default_value="1.0", description="耗电比真的快多少倍, 只有内置飞控用"),
        DeclareLaunchArgument(name="position_noise", default_value="0.02", description="定位误差 m, 只有内置飞控用"),
        DeclareLaunchArgument(name="camera_rate", default_value="4", description="前视相机和热像仪每秒几帧, 电脑慢就调小"),
        DeclareLaunchArgument(name="down_rate", default_value="15", description="向下的相机每秒几帧, 降落用"),
        DeclareLaunchArgument(name="gimbal", default_value="", description="true: 前面的相机装在会俯仰的云台上, 空着看站点要不要"),
        DeclareLaunchArgument(name="front_fov", default_value="", description="前面的可见光相机看多宽 rad, 只有 x500 能改, 空着用站点的"),
        DeclareLaunchArgument(name="shadows", default_value="true", description="要不要影子, 电脑慢就关掉"),
        DeclareLaunchArgument(name="platform_motion", default_value="still", description="平台怎么走: still, line, circle, eight, wander, external"),
        DeclareLaunchArgument(name="platform_speed", default_value="0.6", description="平台走多快 m/s"),
        DeclareLaunchArgument(name="platform_size", default_value="3.0", description="平台走的半径 m，来回走时是离起点最远多少"),
        DeclareLaunchArgument(name="camera_pose", default_value="", description="Gazebo 界面的视角: x y z roll pitch yaw, 空着用默认的"),
        DeclareLaunchArgument(name="folder", default_value="", description="生成的场景放在哪里, 空着就放临时目录"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
