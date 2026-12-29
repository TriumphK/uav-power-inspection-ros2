from dataclasses import dataclass, field


"""
    柜面上的东西在哪里：标识牌、指示灯、旋钮
    ---画柜面贴图（uav_simu）和看柜面（uav_perception）用同一份
    ---坐标：站在柜子前面看，x 朝右，从柜子中线算起；z 朝上，从地面算起，单位 m
    ---换成自己的柜子：量好尺寸，照着加一种，再把站点配置里的 panel 改过来
"""


@dataclass
class Lamp:
    name: str
    title: str
    x: float
    z: float
    color: tuple            # 亮的时候的颜色 (红, 绿, 蓝)
    size: float = 0.07      # 直径


@dataclass
class Knob:
    x: float
    z: float
    size: float = 0.17
    # 指针朝哪边算哪个位置，从正上方顺时针，度
    places: dict = field(default_factory=lambda: {'remote': -45.0, 'local': 45.0})


@dataclass
class Panel:
    label: tuple = (-0.22, 1.95)    # 标识牌中心
    label_size: float = 0.2         # 标识牌边长，含白边
    lamps: list = field(default_factory=list)
    knob: Knob = None
    normal: dict = field(default_factory=dict)      # 正常时应该是什么样


PANELS = {
    # 开关柜、低压柜
    'switch': Panel(
        lamps=[Lamp('closed', '合闸', -0.22, 1.62, (235, 40, 30)), Lamp('open', '分闸', 0.0, 1.62, (30, 210, 70)),
               Lamp('alarm', '告警', 0.22, 1.62, (250, 190, 20))],
        knob=Knob(0.0, 1.32),
        normal={'closed': True, 'open': False, 'alarm': False, 'knob': 'remote'}),
    # 保护屏
    'relay': Panel(
        lamps=[Lamp('run', '运行', -0.22, 1.62, (30, 210, 70)), Lamp('alarm', '告警', 0.0, 1.62, (250, 190, 20)),
               Lamp('trip', '跳闸', 0.22, 1.62, (235, 40, 30))],
        normal={'run': True, 'alarm': False, 'trip': False}),
}
KNOB_TITLES = {'remote': '远方', 'local': '就地'}


def describe(panel, state):
    """把状态写成一句话"""
    lamps = [lamp.title for lamp in PANELS[panel].lamps if state.get(lamp.name)]
    words = [f'{"、".join(lamps)}灯亮' if lamps else '灯都不亮']
    if PANELS[panel].knob is not None:
        words.append('旋钮在' + KNOB_TITLES.get(state.get('knob'), '看不清的位置'))
    return '，'.join(words)


def differences(panel, state, normal):
    """和应该的样子比，返回不一样的地方"""
    out = []
    for lamp in PANELS[panel].lamps:
        if lamp.name in state and state[lamp.name] != normal[lamp.name]:
            out.append(f'{lamp.title}灯{"亮了" if state[lamp.name] else "没有亮"}')
    if PANELS[panel].knob is not None and state.get('knob') != normal['knob']:
        out.append('旋钮在' + KNOB_TITLES.get(state.get('knob'), '看不清的位置'))
    return out
