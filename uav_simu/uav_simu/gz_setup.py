import os

import xacro
import yaml

from ament_index_python.packages import get_package_share_directory

"""
    启动 Gazebo 场景要用的几样东西：无人机放进场景、桥接哪些话题
"""

LEG = {'x500': 0.24, 'fast250': 0.09}       # 机身中心离脚底多高，和 uav_description 里的模型一致


def find_file(package, folder, name):
    """name 可以是包里的配置名（不用写 .yaml），也可以是自己的文件的路径"""
    if os.path.sep in name:
        return name
    return os.path.join(get_package_share_directory(package), folder, name if name.endswith('.yaml') else name + '.yaml')


def drone_model(model, name, pose, flight, **options):
    """展开 xacro，返回可以直接放进场景的 <model>。pose 是 [x, y, z, yaw]"""
    share = get_package_share_directory('uav_description')
    mappings = {'name': name, 'flight': flight}
    mappings.update({k: str(v) for k, v in options.items()})
    document = xacro.process_file(os.path.join(share, 'sdf', model + '.sdf.xacro'), mappings=mappings)
    element = document.getElementsByTagName('model')[0]
    place = document.createElement('pose')
    place.appendChild(document.createTextNode(f'{pose[0]:.4f} {pose[1]:.4f} {pose[2]:.4f} 0 0 {pose[3]:.5f}'))
    element.insertBefore(place, element.firstChild)
    return element.toxml().replace('package://uav_description', 'file://' + share)


def place_on_pads(site, uavs, model):
    """每架停在自己的停机坪上：1 号在 H1，2 号在 H2"""
    out = []
    pads = {p.name: p for p in site.pads}
    for i in range(1, uavs + 1):
        if f'H{i}' not in pads:
            raise RuntimeError(f'站点里没有停机坪 H{i}，放不下 {uavs} 架')
        p = pads[f'H{i}']
        out.append([p.position[0], p.position[1], p.position[2] + LEG[model], p.yaw])
    return out


def topic(ros, gz, ros_type, gz_type, direction='GZ_TO_ROS', lazy=False):
    return {'ros_topic_name': ros, 'gz_topic_name': gz, 'ros_type_name': ros_type, 'gz_type_name': gz_type,
            'direction': direction, 'lazy': lazy}


def write_bridges(folder, uavs, platforms, flight, gimbal=False, zoom=False):
    """
        写桥接配置，返回 (控制用的, [每架相机用的])
        ---相机的话题是 lazy 的：没有节点订阅时不桥接，Gazebo 也就不渲染这个相机
    """
    main = [topic('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock')]
    for i in range(1, uavs + 1):
        main.append(topic(f'/uav{i}/gz/odom', f'/model/uav{i}/odometry', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'))
        if flight == 'gz':
            array = ('ros_gz_interfaces/msg/Float32Array', 'gz.msgs.Float_V')
            main += [topic(f'/uav{i}/gz/setpoint', f'/model/uav{i}/autopilot/setpoint', *array, 'ROS_TO_GZ'),
                     topic(f'/uav{i}/gz/state', f'/model/uav{i}/autopilot/state', *array)]
        if gimbal:
            main += [topic(f'/uav{i}/gimbal/command', f'/model/uav{i}/gimbal/command', 'std_msgs/msg/Float32', 'gz.msgs.Float', 'ROS_TO_GZ'),
                     topic(f'/uav{i}/gimbal/state', f'/model/uav{i}/gimbal/state', 'sensor_msgs/msg/JointState', 'gz.msgs.Model')]
    for name in platforms:
        main += [topic(f'/{name}/odom', f'/model/{name}/odometry', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
                 topic(f'/{name}/cmd_vel', f'/model/{name}/cmd_vel', 'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ')]

    def save(name, topics):
        path = os.path.join(folder, name)
        with open(path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(topics, f, sort_keys=False)
        return path

    cameras = []
    for i in range(1, uavs + 1):
        topics = []
        for camera in ('front', 'thermal', 'down', 'zoom') if zoom else ('front', 'thermal', 'down'):
            topics += [topic(f'/uav{i}/{camera}/image', f'/uav{i}/{camera}/image', 'sensor_msgs/msg/Image', 'gz.msgs.Image', lazy=True),
                       topic(f'/uav{i}/{camera}/camera_info', f'/uav{i}/{camera}/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo', lazy=True)]
        cameras.append(save(f'bridge_uav{i}_cameras.yaml', topics))
    return save('bridge.yaml', main), cameras
