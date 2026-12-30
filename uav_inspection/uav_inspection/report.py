import json
import math
import os
import shutil
import time

from uav_perception.thermal import LEVEL_TITLES, NORMAL, UNKNOWN


"""
    写报告：report.md 给人看，report.json 给别的程序用（report.json 也是打分脚本要的）
    ---先写有问题的，再按杆塔或者房间把每一项都列出来
"""

TASK_TITLES = {'temperature': '测温', 'cabinet': '机柜状态', 'person': '人员', 'insulator': '绝缘子'}


def number(value):
    return None if value is None or not math.isfinite(value) else round(float(value), 3)


def as_dict(result):
    return {'area': result.area, 'item': result.item, 'task': result.task, 'level': int(result.level), 'value': number(result.value),
            'unit': result.unit, 'text': result.text, 'uav': int(result.uav), 'close': bool(result.close), 'confidence': number(result.confidence),
            'position': [number(result.position.x), number(result.position.y)], 'image': result.image}


def size(count):
    return f'{count / 1048576:.1f} MB' if count > 1048576 else f'{count / 1024:.1f} KB'


def write_report(mission, folder, titles):
    """titles：设备编号或者区域名 -> 中文名。返回 report.md 的路径"""
    os.makedirs(folder, exist_ok=True)
    rows = [as_dict(r) for r in mission.results]
    order = {name: i for i, name in enumerate(titles)}
    rows.sort(key=lambda r: (order.get(r['area'], 999), order.get(r['item'], 999), r['task']))
    # 图片和报告放在一起，拷走也能看
    for r in rows:
        if r['image'] and os.path.isfile(r['image']):
            name = os.path.basename(r['image'])
            target = os.path.join(folder, 'images', f"uav{r['uav']}_{name}")
            os.makedirs(os.path.dirname(target), exist_ok=True)
            if os.path.abspath(target) != os.path.abspath(r['image']):
                shutil.copyfile(r['image'], target)
            r['image'] = os.path.relpath(target, folder)
        else:
            r['image'] = ''
    took = (mission.finish or mission.client.now()) - (mission.start or 0.0)
    data = {'site': mission.site.name, 'uavs': mission.uavs, 'seconds': round(took, 1), 'results': rows,
            'stats': {str(k): v for k, v in mission.stats.items()}, 'log': [[round(t - (mission.start or 0.0), 1), text] for t, text in mission.log]}
    with open(os.path.join(folder, 'report.json'), 'w', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False, indent=1)

    def show(r, picture=True):
        name = titles.get(r['item'], r['item']) or titles.get(r['area'], r['area'])
        link = f' [图]({r["image"]})' if picture and r['image'] else ''
        return f'| {name} | {TASK_TITLES.get(r["task"], r["task"])} | {LEVEL_TITLES[r["level"]]} | {r["text"]}{link} | uav{r["uav"]}{"，抵近" if r["close"] else ""} |'

    bad = [r for r in rows if r['level'] not in (NORMAL, UNKNOWN)]
    unsure = [r for r in rows if r['level'] == UNKNOWN]
    head = ['| 设备 | 项目 | 结论 | 说明 | 谁看的 |', '|---|---|---|---|---|']
    text = [f'# {mission.site.name} 巡检报告', '',
            f'{time.strftime("%Y-%m-%d %H:%M")}，{len(mission.uavs)} 架，用时 {took / 60.0:.1f} 分钟。'
            f'一共 {len(rows)} 项，{len(bad)} 项有问题，{len(unsure)} 项没看成。', '']
    text += ['## 有问题的', ''] + (head + [show(r) for r in sorted(bad, key=lambda r: -r['level'])] if bad else ['没有。']) + ['']
    if unsure:
        text += ['## 没看成的，要人去看', ''] + head + [show(r) for r in unsure] + ['']
    areas = sorted({r['area'] for r in rows}, key=lambda a: order.get(a, 999))
    text += ['## 每一项', '']
    for a in areas:
        text += [f'### {titles.get(a, a)}', ''] + head + [show(r) for r in rows if r['area'] == a] + ['']
    text += ['## 机载电脑', '', '| | 看了几次 | 图片 | 图片原来多大 | 回传多大 | 平均每次算多久 |', '|---|---|---|---|---|---|']
    for u, s in mission.stats.items():
        if s['requests']:
            text.append(f'| uav{u} | {s["requests"]} | {s["images"]} 张 | {size(s["raw_bytes"])} | {size(s["sent_bytes"])} | {s["compute_ms"] / s["requests"]:.0f} ms |')
    text += ['', '回传的是文字结论和有问题的小图，不含图片原图。', '', '## 过程', '']
    text += [f'- {t - (mission.start or 0.0):.0f} s：{words}' for t, words in mission.log]
    path = os.path.join(folder, 'report.md')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(text) + '\n')
    return path
