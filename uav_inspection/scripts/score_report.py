#!/usr/bin/env python3
import argparse
import json
import math
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

from uav_inspection.report import TASK_TITLES
from uav_perception import blade, feeder, storage, yard
from uav_perception.thermal import CRITICAL, LEVEL_TITLES, NORMAL, UNKNOWN, judge_clamp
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


def score_items(report, truth, site):
    """线路、小室：每台设备、每个项目都该有一条结论"""
    want = expected(truth, site)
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
    return notes, missed + wrong + unseen


def score_modules(report, truth, site):
    """光伏：有问题的组件、组串一处一处地对，别的组件都不该报"""
    same = {'dirt': 'cover', 'weeds': 'cover'}         # 鸟粪、草在报告里都写成有遮挡或者脏了
    got = {r['item']: r for r in report['results'] if r['task'] == 'module' and r['level'] not in (NORMAL, UNKNOWN)}
    unseen = report.get('unseen', [])
    notes, heat = [], []
    found = named = 0
    for item, fault in truth['faults'].items():
        r = got.pop(item, None)
        if r is None:
            notes.append(f'漏报 {item}：实际 {fault["kind"]}')
            continue
        found += 1
        kind = same.get(fault['kind'], fault['kind'])
        if r['kind'] == kind:
            named += 1
        else:
            notes.append(f'类型不对 {item}：报告“{r["text"]}”，实际 {fault["kind"]}')
        rise = fault.get('rise') or max(c[2] for c in fault['cells'])
        heat.append(abs(r['value'] - truth['module'] - rise))
    notes += [f'误报 {item}：报告“{r["text"]}”' for item, r in got.items()]
    whole = sum(site.columns if item not in site.modules else 1 for item in truth['faults'])
    print(f'{report["site"]}：{len(site.modules)} 块组件，看清 {len(site.modules) - len(unseen)} 块；有问题的 {len(truth["faults"])} 处报出 {found} 处，类型对的 {named} 处，漏 {len(truth["faults"]) - found} 处，'
          f'误报 {len(got)} 处，正常的 {len(site.modules) - whole - len(got)} 块；用时 {report["seconds"]:.0f} s')
    if heat:
        print(f'测温误差：平均 {sum(heat) / len(heat):.2f} 度，最大 {max(heat):.2f} 度')
    return notes, len(truth['faults']) - named + len(got) + len(unseen)


def score_blades(report, truth, site):
    """风机：停机角度准不准，每处缺陷在不在、类型、位置、大小、等级"""
    with open(os.path.join(get_package_share_directory('uav_perception'), 'config', 'blade.yaml'), encoding='utf-8') as f:
        rules = yaml.safe_load(f)
    notes = []
    look = next((r for r in report['results'] if r['task'] == 'rotor' and r['detail']), None)
    if look:
        real, seen = [site.rotor(*angles) for angles in ((math.radians(truth['yaw']), math.radians(truth['azimuth'])), look['detail'][:2])]
        off = max(math.dist(real.at(b, site.radius), seen.at(b, site.radius)) for b in site.blades)
        fixed = site.rotor(seen.yaw, seen.azimuth, {r['area']: r['detail'] for r in report['results'] if r['task'] == 'blade' and not r['item'] and len(r['detail']) == 4})
        if fixed.offsets:
            worst = max(math.dist(real.at(b, r)[:3], fixed.at(b, r)[:3]) for b in fixed.offsets for r in (site.root, 0.5 * site.radius, site.radius))
            print(f'沿着叶片看过以后，{len(fixed.offsets)} 片叶片的位置最多差 {worst:.2f} m')
        print(f'停机角度：机头差 {math.degrees(math.remainder(seen.yaw - real.yaw, 2 * math.pi)):+.1f} 度，叶片差 {math.degrees(math.remainder(seen.azimuth - real.azimuth, 2 * math.pi)):+.1f} 度，叶尖最多差 {off:.2f} m')
    got = [r for r in report['results'] if r['task'] == 'blade' and r['item'] and r['level'] not in (NORMAL, UNKNOWN)]

    def face(r):
        return list(blade.PLACES)[int(r['detail'][0])]
    total = found = named = placed = graded = 0
    away, size, length = [], [], []
    for name, faults in truth['blades'].items():
        for d in faults:
            total += 1
            near = [r for r in got if r['area'] == name and abs(r['detail'][1] - d['r']) < 0.4 + 0.5 * d['length']]
            title = f'叶片 {name} {d["r"]} m 处的{blade.TITLES[d["kind"]]}'
            if not near:
                notes.append(f'漏报 {title}')
                continue
            r = min(near, key=lambda k: (k['kind'] != d['kind'], face(k) != d['at'], abs(k['detail'][1] - d['r'])))
            got.remove(r)
            found += 1
            place = face(r)
            across = abs(math.sin(math.radians(d.get('angle', 0.0)))) > 0.7
            level = blade.grade(d['kind'], 100.0 * d['length'], d['area'], across, d['at'], rules)
            named += r['kind'] == d['kind']
            placed += place == d['at']
            graded += r['level'] == level
            away.append(abs(r['detail'][1] - d['r']))
            if d['kind'] == 'crack':
                length.append(100.0 * abs(r['detail'][3] - d['length']))
            else:
                size.append(abs(r['detail'][5] / d['area'] - 1.0))
            if r['kind'] != d['kind'] or place != d['at'] or r['level'] != level:
                notes.append(f'不全对 {title}：报告“{r["text"]}”，{LEVEL_TITLES[r["level"]]}；实际在{blade.PLACES[d["at"]]}，长 {100.0 * d["length"]:.0f} cm，{d["area"]:.0f} cm2，{LEVEL_TITLES[level]}')
    notes += [f'误报 {r["item"]}：报告“{r["text"]}”' for r in got]
    unseen = [r for r in report['results'] if r['task'] == 'blade' and r['level'] == UNKNOWN]
    notes += [f'叶片 {r["area"]} {r["text"]}' for r in unseen]
    print(f'{report["site"]}：缺陷 {total} 处报出 {found} 处，漏 {total - found} 处，误报 {len(got)} 处；类型对的 {named} 处，在哪一面对的 {placed} 处，等级对的 {graded} 处；用时 {report["seconds"]:.0f} s')
    if away:
        print(f'离叶根的距离：平均差 {sum(away) / len(away):.2f} m' + (f'；面积平均差 {100.0 * sum(size) / len(size):.0f}%' if size else '') + (f'；裂纹长度平均差 {sum(length) / len(length):.0f} cm' if length else ''))
    return notes, total - named + len(got) + len(unseen)


def score_feeder(report, truth, site):
    """馈线：每处灾损在不在、是哪一种；歪的角度、方向差多少；别的杆子、导线都不该报"""
    got = {}
    for r in report['results']:
        if r['task'] == 'feeder' and r['item'] and r['level'] not in (NORMAL, UNKNOWN):
            got.setdefault(r['item'], []).append(r)
    notes, angle, way, along = [], [], [], []
    found = named = 0
    down = {d['item'] for d in truth['damage'] if d['kind'] in ('fallen', 'broken')}
    for d in truth['damage']:
        near = got.pop(d['item'], [])
        title = f'{d["item"]} {feeder.TITLES[d["kind"]]}'
        if not near:
            notes.append(f'漏报 {title}')
            continue
        found += 1
        r = next((k for k in near if k['kind'] == d['kind']), near[0])
        named += r['kind'] == d['kind']
        if r['kind'] != d['kind']:
            notes.append(f'类型不对 {title}：报告“{r["text"]}”')
        if d['kind'] == 'lean' and r['kind'] == 'lean':
            angle.append(abs(r['value'] - d['angle']))
            way.append(abs(math.remainder(r['detail'][4] - d['toward'], 360.0)))
        if d['kind'] in ('tree', 'sheet') and r['kind'] == d['kind']:
            along.append(abs(r['detail'][6] - d['at']))
        if d['kind'] == 'wires' and r['kind'] == 'wires' and round(r['value']) != len(d['wires']):
            notes.append(f'根数不对 {title}：报告“{r["text"]}”，实际断了 {len(d["wires"])} 根')
        notes += [f'多报 {title}：报告“{k["text"]}”' for k in near if k is not r]
    extra = {i: v for i, v in got.items() if not (i in site.spans and {site.spans[i].a, site.spans[i].b} & down)}       # 杆子倒了，连着的导线跟着落地，报不报都行
    notes += [f'误报 {i}：报告“{r["text"]}”' for i, v in extra.items() for r in v]
    unseen = report.get('unseen', [])
    notes += [f'没看清 {i}' for i in unseen]
    total = len(truth['damage'])
    print(f'{report["site"]}：{len(site.poles)} 基杆、{len(site.spans)} 档；有问题的 {total} 处报出 {found} 处，类型对的 {named} 处，漏 {total - found} 处，误报 {len(extra)} 处，没看清 {len(unseen)} 处；用时 {report["seconds"]:.0f} s')
    if angle:
        print(f'歪杆：角度平均差 {sum(angle) / len(angle):.1f} 度，最多 {max(angle):.1f} 度；方向平均差 {sum(way) / len(way):.0f} 度' + (f'；树、异物的位置平均差 {sum(along) / len(along):.1f} m' if along else ''))
    return notes, total - named + len(extra) + len(unseen)


def score_yard(report, truth, site):
    """变电站：每处接头、每相刀闸、每个开关、每块表各一条。拿真的温度、角度、读数按同样的判据判一遍，等级要一样"""
    rules = {}
    for name in ('thermal', 'yard'):
        with open(os.path.join(get_package_share_directory('uav_perception'), 'config', name + '.yaml'), encoding='utf-8') as f:
            rules[name] = yaml.safe_load(f)
    want = {}
    for i, t in truth['joints'].items():
        table = rules['thermal']['bushing' if site.joints[i].kind == 'bushing' else 'clamp']
        want[i, 'temperature'] = (judge_clamp(t, [truth['joints'][k] for k in site.three(i)], truth['ambient'], table)[0], f'{t} 度', t)
    for i, turn in truth['switches'].items():
        want[i, 'switch'] = (yard.judge_switch(turn, site.expected[site.joints[i].device], rules['yard'])[0], f'转了 {turn} 度', 0.5 * sum(turn))
    for i, state in truth['breakers'].items():
        want[i, 'switch'] = (NORMAL if state == site.expected[i] else CRITICAL, {'closed': '合着', 'open': '分着'}[state], None)
    for i, value in truth['meters'].items():
        want[i, 'meter'] = (yard.judge_meter(site, i, value, rules['yard'], truth['meters'].get(f'{site.meters[i].device}-oil'))[0], f'{value}', value)
    got = {(r['item'], r['task']): r for r in report['results']}
    if set(site.bays) - {r['area'] for r in report['results']}:       # 只看了几个间隔
        want = {k: v for k, v in want.items() if k in got}
    notes, heat, angle, dial = [], [], [], []
    bad = found = missed = wrong = other = unseen = 0
    for key, (level, words, value) in want.items():
        r = got.get(key)
        title = f'{key[0]} {TASK_TITLES[key[1]]}'
        bad += level != NORMAL
        if r is None or r['level'] == UNKNOWN:
            unseen += 1
            notes.append(f'没看成 {title}：{r["text"] if r else "报告里没有"}（实际：{words}）')
            continue
        if value is not None:
            if key[1] == 'temperature':
                heat.append(abs(r['value'] - value))
            elif key[1] == 'switch':
                angle.append(abs(r['value'] - value))
            else:
                low, high = site.scales[site.meters[key[0]].kind]['range']
                dial.append(100.0 * abs(r['value'] - value) / (high - low))
                if dial[-1] > 3.0:
                    notes.append(f'读得不准 {title}：报告“{r["text"]}”，实际 {words}')
        if level != NORMAL and r['level'] != NORMAL:
            found += 1
        missed += level != NORMAL and r['level'] == NORMAL
        wrong += level == NORMAL and r['level'] != NORMAL
        other += level != NORMAL and r['level'] not in (NORMAL, level)
        if r['level'] != level:
            notes.append(f'{"漏报" if r["level"] == NORMAL else "误报" if level == NORMAL else "等级不对"} {title}：报告“{r["text"]}”，{LEVEL_TITLES[r["level"]]}；实际 {words}，{LEVEL_TITLES[level]}')
    print(f'{report["site"]}：{len(want)} 项，有问题的 {bad} 处报出 {found} 处，漏 {missed} 处，误报 {wrong} 处，等级不对 {other} 处，没看成 {unseen} 项；用时 {report["seconds"]:.0f} s')
    for name, errors, unit in (('测温', heat, '度'), ('刀闸角度', angle, '度'), ('读表（占量程）', dial, '%')):
        if errors:
            print(f'{name}误差：平均 {sum(errors) / len(errors):.2f} {unit}，最大 {max(errors):.2f} {unit}')
    return notes, missed + wrong + other + unseen


def score_storage(report, truth, site):
    """储能站：每一块地方的温度、每一面的门、每个舱有没有烟；险情看认对了舱没有、都退出去了没有；警戒范围里没有去看的另外数"""
    with open(os.path.join(get_package_share_directory('uav_perception'), 'config', 'storage.yaml'), encoding='utf-8') as f:
        rules = yaml.safe_load(f)
    want, heat = {}, truth['heat']
    fire = truth['smoke']['unit'] if truth.get('smoke') else None
    for part, p in site.parts.items():
        value = heat.get(part, truth['usual'].get(p.kind))
        if part.endswith('-west'):
            value = truth['usual']['skin']
        level = storage.judge_part(p.kind, value, [heat.get(o, truth['usual'].get(site.parts[o].kind)) for o in site.like(part)], truth['ambient'], rules)[0]
        want[part, 'temperature'] = (level, f'{value} 度', value)
    for u in site.units.values():
        for side in dict.fromkeys(site.doors[d].side for d in u.doors):
            opened = [d.rsplit('-', 1)[1] for d in truth['open'] if d.startswith(f'{u.id}-{side}-')]
            want[f'{u.id}-{side}', 'door'] = (1 if opened else NORMAL, f'第 {"、".join(opened)} 扇开着' if opened else '都关着', None)
        want[u.id, 'smoke'] = (CRITICAL if u.id == fire else NORMAL, '在冒烟' if u.id == fire else '没有烟', None)
    got = {(r['item'], r['task']): r for r in report['results']}
    notes, errors = [], []
    bad = found = missed = wrong = other = unseen = fenced = 0
    away = float(site.danger['away'])
    for key, (level, words, value) in want.items():
        r, title = got.get(key), f'{key[0]} {TASK_TITLES[key[1]]}'
        unit = key[0].split('-')[0]
        bad += level != NORMAL
        if r is None or r['level'] == UNKNOWN:
            if fire and unit != fire and site.distance(fire, site.middle(unit)) < away + 9.0:
                fenced += 1                 # 离冒烟的舱太近，本来就不该过去
                bad -= level != NORMAL
            elif unit == fire and key[1] != 'smoke':
                fenced += 1
                bad -= level != NORMAL
            else:
                unseen += 1
                notes.append(f'没看成 {title}：{r["text"] if r else "报告里没有"}（实际：{words}）')
            continue
        if value is not None:
            errors.append(abs(r['value'] - value))
        if level != NORMAL and r['level'] != NORMAL:
            found += 1
        missed += level != NORMAL and r['level'] == NORMAL
        wrong += level == NORMAL and r['level'] != NORMAL
        other += level != NORMAL and r['level'] not in (NORMAL, level)
        if r['level'] != level:
            notes.append(f'{"漏报" if r["level"] == NORMAL else "误报" if level == NORMAL else "等级不对"} {title}：报告“{r["text"]}”，{LEVEL_TITLES[r["level"]]}；实际 {words}，{LEVEL_TITLES[level]}')
    print(f'{report["site"]}：{len(want)} 项，其中 {fenced} 项离冒烟的舱太近、没有过去看；有问题的 {bad} 处报出 {found} 处，漏 {missed} 处，误报 {wrong} 处，等级不对 {other} 处，没看成 {unseen} 项；用时 {report["seconds"]:.0f} s')
    if errors:
        print(f'测温误差：平均 {sum(errors) / len(errors):.2f} 度，最大 {max(errors):.2f} 度')
    fail = missed + wrong + other + unseen
    seen = [r['detail'] for r in report['results'] if r['task'] == 'person']
    real = [p for p in truth['people']]
    match = [p for p in real if any(math.dist(p, d[:2]) < 2.0 for d in seen)]
    extra = [d for d in seen if all(math.dist(p, d[:2]) >= 2.0 for p in real)]
    print(f'人：真的有 {len(real)} 个，看到 {len(match)} 个，多报 {len(extra)} 个')
    notes += [f'没看到 ({p[0]:.0f}, {p[1]:.0f}) 的人' for p in real if p not in match] + [f'多报的人在 ({d[0]:.0f}, {d[1]:.0f})' for d in extra]
    fail += len(extra) + len(real) - len(match)
    r = got.get((fire, 'smoke')) if fire else None
    if r is not None and r['level'] == CRITICAL and len(r['detail']) >= 7:
        first, out, closest, looks, smoke, hot, rate = [v if v is not None else float('nan') for v in r['detail'][:7]]
        print(f'险情：起飞后 {first:.0f} s 发现，{out:.0f} s 以后都在 {away:.0f} m 以外，后来最近到过 {closest:.1f} m；在远处看了 {looks:.0f} 次，{smoke:.0f} 次有烟，最热 {hot:.0f} 度')
        if not closest >= away - 0.5:
            notes.append(f'退出去以后又靠近到 {closest:.1f} m')
            fail += 1
    return notes, fail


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
    site = load_site(args.site)
    notes, bad = {'solar': score_modules, 'turbine': score_blades, 'feeder': score_feeder, 'yard': score_yard, 'storage': score_storage}.get(site.kind, score_items)(report, truth, site)
    for n in notes:
        print('  ' + n)
    return 0 if bad == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
