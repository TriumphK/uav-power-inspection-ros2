#!/usr/bin/env python3
import argparse
import sys

from uav_sites import load_site


"""
    把站点配置里的障碍物导出成地图，uav_agent_node 避碰、绕路用。launch 会自动做，单独跑是为了检查
    ---用法：ros2 run uav_sites site_map.py 配置文件 [--output map.yaml]
"""


def main():
    parser = argparse.ArgumentParser(description='导出站点的障碍物地图')
    parser.add_argument('site', help='uav_sites/config 里的配置文件')
    parser.add_argument('--output', help='写到哪个文件，不写就只检查')
    args = parser.parse_args()
    site = load_site(args.site)
    world = site.map()
    print(f'{site.name}：{len(world.capsules)} 段线、{len(world.boxes)} 个长方体、{len(site.pads)} 个停机坪')
    bad = [p.name for p in site.pads if world.margin([p.position[0], p.position[1], p.position[2] + 1.5]) < 0.3]
    if bad:
        print('这些停机坪上方离障碍物太近：' + '、'.join(bad))
    if args.output:
        world.save(args.output)
        print('写到了 ' + args.output)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
