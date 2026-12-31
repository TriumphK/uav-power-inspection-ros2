import itertools

from uav_perception.feeder import OUTAGE, TITLES
from uav_perception.thermal import SERIOUS

"""
    灾损清单 -> 抢修顺序：哪几段现在就能送电，剩下的先修哪一段
    ---按开关把馈线分成几段，一段里的问题都处理好、它上面的几段也都有电，这一段才能送电
    ---一段里有没看清的杆子、档，不能说这一段没有问题：先派人去看，看过了才能送
    ---顺序全部试一遍，挑“停电的户数乘以停多久”加起来最小的。每种问题要修多久写在站点配置的 repair 里
"""


def must_fix(result):
    """不处理好不能送电的：断线、倒杆这些，还有歪得厉害的"""
    return result.kind in OUTAGE or result.level >= SERIOUS


def hours_of(site, results, unseen=()):
    """{哪一段: 修好要多久 h}，只有要停电处理的，和没看清、要去看一眼的"""
    out = {}
    for item in unseen:
        zone = site.zone_of(item)
        out[zone] = out.get(zone, 0.0) + float(site.data['repair']['look'])
    for r in results:
        if must_fix(r):
            zone = site.zone_of(r.item)
            out[zone] = out.get(zone, 0.0) + float(site.data['repair'][r.kind])
    return out


def finish_times(site, hours, order, crews):
    """按 order 的顺序一段一段地修，有 crews 个班：{哪一段: 什么时候送上电 h}"""
    free, done = [0.0] * crews, {}
    for zone in order:
        k = free.index(min(free))
        free[k] += hours[zone]
        done[zone] = free[k]
    out = {}
    for zone in site.zones():               # 靠电源的在前面
        up = site.parent(zone)
        out[zone] = max(done.get(zone, 0.0), out[up] if up else 0.0)
    return out


def plan(site, results, crews=1, unseen=()):
    """
        返回 {'users': 全线多少户, 'now': [现在就能送电的段], 'open': [要先拉开的开关], 'steps': [(哪一段, 修多久, 什么时候送上电, 恢复多少户)], 'lost': 户·小时}
    """
    zones, hours = site.zones(), hours_of(site, results, unseen)
    users = {z: site.users(names) for z, names in zones.items()}
    best = None
    for order in itertools.permutations(hours) if len(hours) <= 7 else [sorted(hours, key=lambda z: hours[z] / max(1, users[z]))]:
        done = finish_times(site, hours, order, crews)
        lost = sum(users[z] * done[z] for z in zones)
        score = (round(lost, 6), max(done.values(), default=0.0), order)
        if best is None or score < best[0]:
            best = (score, order, done)
    _, order, done = best if best else (None, (), {z: 0.0 for z in zones})
    now = [z for z in zones if done[z] == 0.0]
    steps = []
    for z in order:         # 修好这一段，它和后面跟着能送电的一共多少户
        back = sum(users[k] for k in zones if done[k] > 0.0 and done[k] == done[z] and last_of(site, k, hours, done) == z)
        steps.append((z, hours[z], done[z], back))
    return {'users': sum(users.values()), 'now': now, 'open': [z for z in hours if site.parent(z) in now], 'steps': steps, 'lost': sum(users[z] * done[z] for z in zones)}


def last_of(site, zone, hours, done):
    """这一段是等哪一段修好了才送上电的"""
    way = []
    while zone:
        way.append(zone)
        zone = site.parent(zone)
    waits = [z for z in way if z in hours and done[z] == done[way[0]]]
    return waits[-1] if waits else ''


def materials(site, results):
    """要带多少料：电杆几基，导线几米"""
    poles = sum(r.kind in ('fallen', 'broken', 'missing') for r in results)
    wire = sum(float(r.value) * site.spans[r.item].length for r in results if r.kind == 'wires' and r.item in site.spans)
    out = []
    if poles:
        out.append(f'电杆 {poles} 基，横担 {poles} 副，绝缘子 {3 * poles} 只')
    if wire:
        out.append(f'导线约 {wire:.0f} m')
    return '；'.join(out)


def words(site, results, crews=1, unseen=()):
    """写进报告最前面的几句话"""
    p = plan(site, results, crews, unseen)
    zones = site.zones()
    name = lambda z: f'{z} 段（{zones[z][0]} 到 {zones[z][-1]}）'
    if not p['steps']:
        return [f'全线 {p["users"]} 户，没有看到要停电处理的问题。']
    out = []
    if p['now']:
        out.append(f'先拉开 {"、".join(p["open"])} 的开关，{"、".join(name(z) for z in p["now"])}没有问题，可以先送电，恢复 {sum(site.users(zones[z]) for z in p["now"])} 户。')
    else:
        first = next(iter(zones))
        broken = any(must_fix(r) and site.zone_of(r.item) == first for r in results)
        out.append(f'全线 {p["users"]} 户，从头一段起就有{"问题，修好" if broken else "没看清的，看过"}之前都送不了电。')
    steps = []
    for i, (z, hours, when, back) in enumerate(p['steps'], 1):
        what = [f'{r.item} {TITLES[r.kind]}' for r in results if must_fix(r) and site.zone_of(r.item) == z]
        blind = [k for k in unseen if site.zone_of(k) == z]
        if blind:
            what.append(f'{"、".join(blind[:6])}{" 等" if len(blind) > 6 else ""} {len(blind)} 处没有看清，**看过没有问题才能送电**')
        what = '、'.join(what)
        steps.append(f'{i}. {name(z)}：{what}，大约 {hours:g} h，开工 {when:g} h 后送电，恢复 {back} 户' if back else f'{i}. {name(z)}：{what}，大约 {hours:g} h')
    out.append(f'{crews} 个抢修班时，按这个顺序修，停电的户数乘以时间最少（{p["lost"]:.0f} 户·小时）：\n\n' + '\n'.join(steps))
    need = materials(site, results)
    if need:
        out.append(f'要带的料：{need}。')
    return out
