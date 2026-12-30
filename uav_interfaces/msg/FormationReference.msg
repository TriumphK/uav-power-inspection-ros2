# 编队的目标，每秒 50 次。谁在里面、谁该在哪里、整个编队走到哪了，都在这一条里
uint8 IDLE=0        # 没有编队
uint8 GATHERING=1   # 等人到齐
uint8 FORMING=2     # 正在排队形
uint8 HOLDING=3     # 排好了，停着
uint8 MOVING=4      # 排好了，在走
uint8 HOMING=5      # 解散，各自回家

std_msgs/Header header
uint8 phase
string pattern
geometry_msgs/Point position        # 编队中心，没有哪一架真的在这里
geometry_msgs/Vector3 velocity
float32 yaw
float32 yaw_rate
FormationSlot[] slots
uint8[] going_home                  # 让这几架返航
int32 reached                       # 这条路已经到了几个航点
bool waiting                        # 正停在航点上
bool finished                       # 路走完了
float32 worst_error                 # 离自己位置最远的一架差多少 m
