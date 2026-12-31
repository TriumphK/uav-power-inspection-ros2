# 一条巡检结果
uint8 NORMAL=0      # 正常
uint8 NOTICE=1      # 一般异常，记下来，下次再看
uint8 SERIOUS=2     # 严重异常，尽快处理
uint8 CRITICAL=3    # 危险异常，马上处理
uint8 UNKNOWN=4     # 没看清，要重新看

std_msgs/Header header
uint8 uav           # 哪一架看的
string area         # 杆塔、房间、支架、叶片、线路、间隔或者电池舱
string item         # 设备编号
string task         # temperature 测温，cabinet 机柜状态，person 人员，insulator 绝缘子，module 光伏组件，rotor 叶片停在哪里，blade 叶片表面，feeder 杆子、导线，switch 分合位置，meter 读表，door 舱门，smoke 冒烟
string kind         # 哪一种问题：光伏组件的 hot 热斑、diode 旁路二极管导通，叶片的 erosion 腐蚀、crack 裂纹，馈线的 fallen 倒了、wires 断线……见 uav_perception/README.md
uint8 level
float32 value       # 温度、人数这一类的数
float32 around      # 测温：同一台设备别的地方一般多少度，没有同类可比时拿它比；不知道就是 NaN
string unit
string text         # 给人看的说明
string image        # 留下来的图片，存在机载电脑的哪里
uint8[] thumbnail   # 有问题时附一张小图，jpg，平时空着
float32 confidence  # 0 到 1
geometry_msgs/Point position    # 在 map 里的位置，人、热点、缺陷；不知道就是 NaN
float32[] detail    # 别的数，每种项目不一样，见 uav_perception/README.md
bool close          # 是抵近看的结果
