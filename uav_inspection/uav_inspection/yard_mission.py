import math

from uav_fleet.fleet_client import waypoint
from uav_inspection.mission import RANK, Mission
from uav_inspection.share import share
from uav_perception import yard
from uav_perception.thermal import CRITICAL, NORMAL, UNKNOWN, judge_clamp

# 找不到表盘时，在四周找一圈：往左、往下转多少度，往旁边挪多少 m（可能正好被导线挡住了）。长焦一眼能看到左右 6.9 度、上下 5.2 度
AROUND = [(0.0, 0.0, 0.0), (4.6, 0.0, 0.0), (-4.6, 0.0, 0.0), (0.0, 0.0, 0.7), (0.0, 0.0, -0.7), (0.0, 3.4, 0.0), (0.0, -3.4, 0.0),
          (4.6, 3.4, 0.0), (-4.6, 3.4, 0.0), (4.6, -3.4, 0.0), (-4.6, -3.4, 0.0), (9.2, 0.0, 0.0), (-9.2, 0.0, 0.0)]
APART = {'temperature': 5.0, 'switch': 6.0}      # 两次看出来差这么多度以上，就是有一次没有看对


class YardMission(Mission):
    """
        变电站巡检：编队起飞，按间隔分开，每架看几个间隔
        ---一排设备看一眼：红外测三相接头，刀闸顺便看转到哪里了；表用长焦一块一块地读，开关的分合指示牌跟着压力表一起看
        ---三相互相比温度；读数和铭牌、投运时的数比；分合和运行方式比
        ---有问题的、没看清的，换到另一边再看一次
    """

    def __init__(self, node, site, uavs, ambient, speed=0.0, bays=None):
        super().__init__(node, site, uavs)
        self.ambient = ambient                  # 环境温度，用站里的气象仪
        self.speed = speed or site.patrol['speed']
        self.bays = [str(b) for b in bays] if bays else list(site.bays)
        self.titles = site.titles()
        self.yard_rules = self.load_rules('yard')
        self.trim = {u: (0.0, 0.0) for u in self.uavs}      # 每一架看表时总是偏多少：机头朝向的误差变得很慢，上一块表偏多少，下一块先扣掉
        self.plan = {}

    def run(self):
        client, site = self.client, self.site
        if not client.wait_ready(self.uavs, 120.0):
            raise RuntimeError('有的飞机没有准备好：' + client.not_ready(self.uavs))
        self.start = client.now()
        pads = [p.position for p in site.pads if p.name in {f'H{u}' for u in self.uavs}]
        middle = [sum(p[k] for p in pads) / len(pads) for k in (0, 1)]
        self.say(f'{len(self.uavs)} 架起飞，巡 {site.name}，{len(self.bays)} 个间隔')
        self.order('起飞集合', lambda: client.form('line', self.uavs, 4.0, (middle[0], middle[1], site.patrol['height']), 0.0))
        self.plan = self.share_bays()
        for u, mine in self.plan.items():
            self.say(f'uav{u} 去 {"、".join(self.titles[b] for b, _ in mine) or "（没有间隔）"}')
        self.together([(self.one, u, mine) for u, mine in self.plan.items() if mine])
        self.say('巡检结束，返航')
        self.go_home()
        self.finish = client.now()

    def share_bays(self):
        """哪一架看哪几个间隔、从哪一头开始：让最晚看完的那架尽量早"""
        jobs = []
        for b in self.bays:
            stops = self.site.stops(b)
            jobs.append((tuple(stops[0].position), tuple(stops[-1].position), self.site.seconds(b), True))
        plan = share({u: self.at(u) for u in self.uavs}, jobs, speed=self.speed)
        return {u: [(self.bays[i], flip) for i, flip in mine] for u, mine in plan.items()}

    # ---------- 一个间隔 ----------
    def one(self, uav, mine):
        for bay, flip in mine:
            try:
                self.visit(uav, bay, self.site.stops(bay)[::-1 if flip else 1])
            except Exception as e:      # 这个间隔出了问题，下一个接着看
                self.say(f'uav{uav} 在{self.titles[bay]}出错：{e!r}')
        self.client.command(uav, 6)     # 不等别的，自己先回去

    def visit(self, uav, bay, stops):
        self.say(f'uav{uav} 到{self.titles[bay]}')
        reads = {}                      # 表的读数，油位要和油温一起看，最后再判断
        for stop in stops:
            if self.blind[uav] > 1:         # 连着几次没有看成，多半是相机坏了，不用再过去
                self.give_up(uav, bay, stop)
                continue
            if stop.zoom:
                for r in self.read(uav, bay, stop):
                    if r.task == 'meter':
                        reads[r.item] = r
                    else:
                        self.conclude(self.judge_breaker(r))
                continue
            results = self.judge(self.see(uav, bay, stop))
            # 看设备的时候顺便知道了画面偏多少，下面看表先扣掉。变压器顶上的套管太短，对得不准，不用它的
            off = next((list(r.detail) for r in results if r.task == 'temperature' and len(r.detail) == 2 and self.site.joints[r.item].kind != 'bushing'), None)
            if off:
                self.trim[uav] = tuple(off)
            if any(r.level != NORMAL for r in results):
                results = self.again(uav, bay, stop, results)
            for r in results:
                self.conclude(r)
        for item, r in reads.items():
            if r.level != UNKNOWN:
                oil = reads.get(f'{self.site.meters[item].device}-oil')
                r.level, r.text = yard.judge_meter(self.site, item, r.value, self.yard_rules, oil.value if oil is not None and oil.level != UNKNOWN else None)
            self.conclude(r)
        bad = [r for r in self.results if r.area == bay and r.level not in (NORMAL, UNKNOWN)]
        self.say(f'{self.titles[bay]}看完，{len(bad)} 处有问题')

    def give_up(self, uav, bay, stop):
        for item in stop.items:
            for task in stop.tasks:
                r = self.unknown(uav, bay, item, task, '相机看不了，没有过去看')
                if task == 'lamp':
                    r.task, r.item = 'switch', self.site.meters[item].device
                self.conclude(r, quiet=True)

    def go(self, uav, stop, aim=(0.0, 0.0)):
        return self.fly(uav, [waypoint(*stop.position, stop.yaw + aim[0])], 120.0, speed=self.speed)

    def see(self, uav, bay, stop):
        """看一排设备"""
        if not self.go(uav, stop):
            return [self.unknown(uav, bay, i, t, '没有飞到') for t in stop.tasks for i in stop.items]
        return self.look(uav, bay, stop.items, stop.tasks, pitch=stop.pitch)

    # ---------- 测温、刀闸 ----------
    def judge(self, results):
        """三相一起判断"""
        heats = {r.item: r for r in results if r.task == 'temperature' and r.level != UNKNOWN}
        values = {i: r.value for i, r in heats.items()}
        for i, r in heats.items():
            rules = self.rules['bushing' if self.site.joints[i].kind == 'bushing' else 'clamp']
            r.level, _, r.text = judge_clamp(r.value, [values[k] for k in self.site.three(i) if k in values], self.ambient, rules)
        for r in results:
            if r.task == 'switch' and r.level != UNKNOWN:
                r.level, r.text, r.kind = yard.judge_switch(list(r.detail), self.site.expected[self.site.joints[r.item].device], self.yard_rules)
        return results

    def again(self, uav, bay, stop, first):
        """
            站到另一边再看一次。两次都看清了的，听第二次的，说法不一样时写明白
            ---刀闸两次都没看清的，再换个地方看第三次
            ---第二次看着没有第一次严重、数又差得多的，也看第三次：多半是有一边被挡住了，不能就当成正常。
               刀闸的角度从哪边看都该一样，差得多就是有一次看错了，不管哪一次严重都看第三次
        """
        self.say(f'uav{uav} 换到另一边，再看一次 {"、".join(dict.fromkeys(r.item for r in first if r.level != NORMAL))}')
        second = {(r.item, r.task): r for r in self.judge(self.see(uav, bay, self.site.elsewhere(stop)))}
        out, clash = [], {}
        for r in first:
            s = second.get((r.item, r.task))
            if s is None or s.level == UNKNOWN:
                out.append(s if s is not None and self.agree(r, s) else r)
                continue
            odd = r.level != s.level or r.level != NORMAL if r.task == 'switch' else RANK[r.level] > RANK[s.level]
            if odd and r.level != UNKNOWN and abs(r.value - s.value) > APART.get(r.task, math.inf):
                clash[len(out)] = r, s
            elif r.level not in (UNKNOWN, s.level):
                s.text += f'（第一次看是：{r.text}）'
            s.close = r.level not in (NORMAL, UNKNOWN)
            out.append(s)
        vague = [k for k, r in enumerate(out) if r.task == 'switch' and r.level == UNKNOWN]
        if vague or clash:
            third = {(r.item, r.task): r for r in self.judge(self.see(uav, bay, self.site.elsewhere(stop, 0.7)))}
            for k in vague:
                s = third.get((out[k].item, 'switch'))
                if s is not None and (s.level != UNKNOWN or any(self.agree(r, s) for r in (out[k], second.get((out[k].item, 'switch'))) if r is not None)):
                    out[k] = s
            for k, (r, s) in clash.items():
                out[k] = self.settle(r, s, third.get((r.item, r.task)))
        return out

    @staticmethod
    def settle(r, s, t):
        """
            第一次 r、换到另一边的 s 差得多：听第三次 t 的，它和哪一次一样，哪一次就看对了
            ---三次里只有一次有问题，也不写正常；三次都不一样的，按最严重的写。都要人去核对
        """
        worst, other = (r, s) if RANK[r.level] >= RANK[s.level] else (s, r)
        if t is None or t.level == UNKNOWN:
            worst.text += f'（{"换到另一边" if worst is r else "第一次"}看是：{other.text}，要核对）'
            return worst
        t.close = True
        if t.level == NORMAL:
            t.level, t.text = UNKNOWN, f'三次里有一次是：{worst.text}；最后一次是：{t.text}。要人去核对'
            return t
        same, odd = (r, s) if abs(t.value - r.value) <= abs(t.value - s.value) else (s, r)
        if abs(t.value - same.value) <= APART[r.task]:
            t.text += f'（{"换到另一边" if odd is s else "第一次"}看是：{odd.text}，' + ('多半是被挡住了）' if r.task == 'temperature' else '和另外两次对不上）')
            return t
        worst = max((r, s, t), key=lambda k: RANK[k.level])
        worst.text += '（三次看的都不一样：' + '；'.join(f'{k.value:.0f} 度' for k in (r, s, t)) + '，要核对）'
        return worst

    def agree(self, r, s):
        """刀闸：从两边看都不大清楚，但是看出来的角度一样，也算看清了，取平均，记在第二次的结果上"""
        if r.task != 'switch' or not r.level == s.level == UNKNOWN or min(r.confidence, s.confidence) < 0.35 or max((abs(a - b) for a, b in zip(r.detail, s.detail)), default=90.0) > 6.0:
            return False
        s.detail, s.value = [0.5 * (a + b) for a, b in zip(r.detail, s.detail)], 0.5 * (r.value + s.value)
        s.confidence, s.level = 1.0 - (1.0 - r.confidence) * (1.0 - s.confidence), NORMAL
        self.judge([s])
        s.text += '（有两次都不大清楚，看出来的一样）'
        return True

    # ---------- 看表 ----------
    def read(self, uav, bay, stop, tries=16):
        """
            用长焦看一块表。飞机的朝向会差两三度，长焦一眼只有七度宽，表不一定在画面里
            ---看到表盘、但是偏了或者没拍全，照着偏的多少转过去；没有看到就在四周找一圈
            ---正对着了还是读不出来，多半是被导线挡住了，往旁边挪一点
            ---压力表旁边还有分合指示牌：表读出来了、牌没看清，也照上面的办法再看，表不用重读
        """
        first, left, aim, moved, best = stop, list(AROUND), self.trim[uav], 0, {}
        for _ in range(tries):
            if not self.go(uav, stop, aim):
                break
            results = self.look(uav, bay, stop.items, stop.tasks, pitch=stop.pitch + aim[1], state=self.trim[uav])
            for r in results:
                if r.task == 'lamp':        # 没有收到答复，结论还是记在开关上
                    r.task, r.item = 'switch', self.site.meters[r.item].device
                if r.task not in best or best[r.task].level == UNKNOWN:
                    best[r.task] = r
            r = results[0]
            off = [float(v) for v in r.detail]
            if r.level != UNKNOWN:
                self.trim[uav] = (aim[0] + off[0], aim[1] + off[1])
            if self.blind[uav] or all(k.level != UNKNOWN for k in best.values()):     # 没有拍到图的，转来转去也没有用
                break
            if len(off) == 2 and max(abs(v) for v in off) > 0.008:
                aim = (aim[0] + off[0], aim[1] + off[1])
            elif len(off) == 2 and moved < 2:
                moved += 1
                stop = self.site.elsewhere(stop, 0.7 if moved == 1 else -1.4)
            elif r.level != UNKNOWN:
                break
            else:
                left.pop(0)
                if not left:
                    break
                aim = (self.trim[uav][0] + math.radians(left[0][0]), self.trim[uav][1] + math.radians(left[0][1]))
                stop = self.site.elsewhere(first, left[0][2]) if left[0][2] else first
        return list(best.values()) or [self.unknown(uav, bay, stop.items[0], 'meter', '没有飞到')]

    def judge_breaker(self, r):
        """开关的分合指示牌和运行方式对不对得上"""
        if r.level != UNKNOWN:
            want = self.site.expected[r.item]
            if r.kind != want:
                r.level, r.text = CRITICAL, f'{r.text}，应该' + {'closed': '合着', 'open': '分着'}[want]
        return r
