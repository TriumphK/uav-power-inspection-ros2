# 一条巡检结果
uint8 NORMAL=0      # 正常
uint8 NOTICE=1      # 一般缺陷，记下来，下次再看
uint8 SERIOUS=2     # 严重缺陷，尽快处理
uint8 CRITICAL=3    # 危急缺陷，马上处理
uint8 UNKNOWN=4     # 没看清，要重新看

std_msgs/Header header
uint8 uav           # 哪一架看的
string area         # 杆塔或者房间
string item         # 设备编号
string task         # temperature 测温，cabinet 机柜状态，person 人员，insulator 绝缘子
uint8 level
float32 value       # 温度、人数这一类的数
string unit
string text         # 给人看的说明
string image        # 留下来的图片，存在机载电脑的哪里
float32 confidence  # 0 到 1
bool close          # 是抵近看的结果
