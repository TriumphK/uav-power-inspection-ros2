# 一条巡检结果
uint8 NORMAL=0      # 正常
uint8 NOTICE=1      # 一般异常，记下来，下次再看
uint8 SERIOUS=2     # 严重异常，尽快处理
uint8 CRITICAL=3    # 危险异常，马上处理
uint8 UNKNOWN=4     # 没看清，要重新看

std_msgs/Header header
uint8 uav           # 哪一架看的
string area         # 杆塔或者房间
string item         # 设备编号
string task         # temperature 测温，cabinet 机柜状态，person 人员，insulator 绝缘子
uint8 level
float32 value       # 温度、人数这一类的数
float32 around      # 测温：同一台设备别的地方一般多少度，没有同类可比时拿它比；不知道就是 NaN
string unit
string text         # 给人看的说明
string image        # 留下来的图片，存在机载电脑的哪里
uint8[] thumbnail   # 有问题时附一张小图，jpg，平时空着
float32 confidence  # 0 到 1
geometry_msgs/Point position    # 在 map 里的位置，人、热点；不知道就是 NaN
bool close          # 是抵近看的结果
