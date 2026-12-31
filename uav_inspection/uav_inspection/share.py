import itertools
import math

"""
    几件活分给几架：谁做哪几件、按什么顺序、每一件从哪一头开始，让最晚做完的那架尽量早
    ---活不多（十件以内），直接算出最好的分法；再多就一件一件地给最早能做完的那架
"""


def best_orders(start, jobs, home, speed):
    """
        一架从 start 出发，做任意几件活最少要多久。jobs 是 [(从哪里, 到哪里, 做多久 s, 能不能倒过来做)]
        ---返回 {做了哪几件（二进制）: (多久, [(第几件, 是不是倒过来)])}，回到 home 的路也算在里面
    """
    n = len(jobs)
    ends = [[(a, b), (b, a)] if back else [(a, b)] for a, b, _, back in jobs]
    table = {}
    for i in range(n):
        for f, (a, _) in enumerate(ends[i]):
            table[1 << i, i, f] = (math.dist(start, a) / speed + jobs[i][2], None)
    for done in range(1, 1 << n):
        for i in range(n):
            for f in range(len(ends[i])):
                here = table.get((done, i, f))
                if here is None:
                    continue
                for j in range(n):
                    if done >> j & 1:
                        continue
                    for g, (a, _) in enumerate(ends[j]):
                        cost = here[0] + math.dist(ends[i][f][1], a) / speed + jobs[j][2]
                        key = (done | 1 << j, j, g)
                        if key not in table or cost < table[key][0]:
                            table[key] = (cost, (done, i, f))
    out = {0: (0.0, [])}
    for (done, i, f), (cost, _) in table.items():
        cost += math.dist(ends[i][f][1], home) / speed
        if done not in out or cost < out[done][0]:
            order, key = [], (done, i, f)
            while key is not None:
                order.append((key[1], bool(key[2])))
                key = table[key][1]
            out[done] = (cost, order[::-1])
    return out


def share(starts, jobs, homes=None, speed=5.0):
    """
        starts 是 {几号机: 现在在哪里}，homes 是 {几号机: 做完回到哪里}，不写就不算回去的路
        ---返回 {几号机: [(第几件活, 是不是倒过来做)]}
    """
    uavs, n = list(starts), len(jobs)
    if not n or not uavs:
        return {u: [] for u in uavs}
    if n > 10 or len(uavs) ** n > 70000:
        return in_turn(starts, jobs, speed)
    tables = [best_orders(starts[u], jobs, (homes or starts)[u], speed) for u in uavs]
    best = None
    for choice in itertools.product(range(len(uavs)), repeat=n):
        mine = [0] * len(uavs)
        for i, k in enumerate(choice):
            mine[k] |= 1 << i
        times = [table[m][0] for table, m in zip(tables, mine)]
        score = (round(max(times), 3), sum(times))
        if best is None or score < best[0]:
            best = (score, mine)
    return {u: table[m][1] for u, table, m in zip(uavs, tables, best[1])}


def in_turn(starts, jobs, speed):
    """活太多时：每次把一件活给做完它最早的那架"""
    at, busy, out, left = dict(starts), {u: 0.0 for u in starts}, {u: [] for u in starts}, set(range(len(jobs)))
    while left:
        cost, u, i, flip = min((busy[u] + math.dist(at[u], jobs[i][1 if flip else 0]) / speed + jobs[i][2], u, i, flip)
                               for u in starts for i in left for flip in ((False, True) if jobs[i][3] else (False,)))
        busy[u], at[u] = cost, jobs[i][0 if flip else 1]
        out[u].append((i, flip))
        left.discard(i)
    return out
