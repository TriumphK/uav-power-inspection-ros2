#!/usr/bin/env python3
import argparse
import json
import math
import sys

import yaml

from uav_perception.thermal import NORMAL, UNKNOWN
from uav_sites import load_site
from uav_sites.panels import PANELS, differences

"""
    仿真里打分：拿 report.json 和场景的真实情况 truth.yaml 比，列出漏掉的、报错的
    ---score_report.py 报告文件夹/report.json 场景文件夹/truth.yaml 站点配置.yaml
"""


def expected(truth, site):
    """每一项应该是什么：{(设备或者房间, 项目): (该不该报, 说明, 怎么核对数值)}"""
    out = {}
    for name, s in truth.get('strings', {}).items():
        out[(name, 'insulator')] = (bool(s['missing'] or s['burnt']), f"缺 {s['missing']} 烧 {s['burnt']}", ('discs', sorted(s['missing'] + s['burnt'])))
        others = [v['clamp'] for k, v in truth['strings'].items() if k[:-1] == name[:-1] and k != name]
        hot = s['clamp'] - sorted(others)[len(others) // 2] > 5.0
        out[(name, 'temperature')] = (hot, f"{s['clamp']} 度", ('value', s['clamp']))
    cabinets = truth.get('cabinets', {})
    for name, c in cabinets.items():
        cabinet = site.cabinet(name)
        if cabinet.panel in PANELS:
            wrong = differences(cabinet.panel, c, cabinet.normal)
            out[(name, 'cabinet')] = (bool(wrong), '，'.join(wrong) or '正常', None)
        same = sorted(v['hot'] for k, v in cabinets.items() if k[0] == name[0])
        out[(name, 'temperature')] = (c['hot'] - same[0] >= 10.0, f"{c['hot']} 度", ('value', c['hot']))
    if 'people' in truth:
        for room in site.rooms:
            if 'person' in room.tasks:
                n = sum(p['room'] == room.name for p in truth['people'])
                out[(room.name, 'person')] = (n > 0, f'{n} 个人', ('value', float(n)))
    return out


def main():
    parser = argparse.ArgumentParser(description='仿真里给巡检报告打分')
    parser.add_argument('report')
    parser.add_argument('truth')
    parser.add_argument('site')
    args = parser.parse_args()
    with open(args.report, encoding='utf-8') as f:
        report = json.load(f)
    with open(args.truth, encoding='utf-8') as f:
        truth = yaml.safe_load(f)
    want = expected(truth, load_site(args.site))
    got = {(r['item'] or r['area'], r['task']): r for r in report['results']}
    found = missed = wrong = right = unseen = avoided = 0
    heat, notes = [], []
    for key, (bad, why, check) in want.items():
        r = got.get(key)
        if r is not None and '旁边有人' in r['text']:
            avoided += 1        # 有人就不过去，本来就该这样
            continue
        if r is None or r['level'] == UNKNOWN:
            unseen += 1
            notes.append(f'没看成 {key[0]} {key[1]}：{r["text"] if r else "报告里没有"}（实际：{why}）')
            continue
        alarm = r['level'] != NORMAL
        if bad and alarm:
            found += 1
            if check and check[0] == 'discs' and not all(str(i) in r['text'] for i in check[1]):
                notes.append(f'第几片不对 {key[0]}：报告“{r["text"]}”，实际 {why}')
        elif bad:
            missed += 1
            notes.append(f'漏报 {key[0]} {key[1]}：报告“{r["text"]}”，实际 {why}')
        elif alarm:
            wrong += 1
            notes.append(f'误报 {key[0]} {key[1]}：报告“{r["text"]}”，实际 {why}')
        else:
            right += 1
        if check and check[0] == 'value' and key[1] == 'temperature' and r['value'] is not None and math.isfinite(r['value']):
            heat.append(abs(r['value'] - check[1]))
    print(f'{report["site"]}：{len(want)} 项，有问题的 {found + missed} 处报出 {found} 处，漏 {missed} 处，误报 {wrong} 处，正常的 {right} 项，没看成 {unseen} 项，旁边有人没过去 {avoided} 项；用时 {report["seconds"]:.0f} s')
    if heat:
        print(f'测温误差：平均 {sum(heat) / len(heat):.2f} 度，最大 {max(heat):.2f} 度')
    for n in notes:
        print('  ' + n)
    return 0 if missed == 0 and wrong == 0 and unseen == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
