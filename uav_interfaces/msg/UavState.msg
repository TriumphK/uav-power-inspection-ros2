# 每架无人机不停地报告自己的情况。邻机避碰、编队管理、界面都用它
uint8 OFFLINE=0     # 没有定位或者飞控没连上
uint8 LANDED=1      # 停在地上，已上锁
uint8 TAKEOFF=2     # 起飞
uint8 HOLD=3        # 悬停待命
uint8 FLY=4         # 单独飞行
uint8 FORMATION=5   # 在编队里
uint8 TASK=6        # 脱队做任务
uint8 REJOIN=7      # 归队
uint8 RETURN=8      # 返航
uint8 LANDING=9     # 降落
uint8 FAILSAFE=10   # 出了问题，正在按备用办法处理

std_msgs/Header header
uint8 id                # 几号机，从 1 开始
uint8 mode
string mode_name
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float32 yaw
float32 radius          # 算上桨叶的半径 m，避碰用
float32 battery         # 0 到 1
bool available          # 愿意进编队
bool independent        # 单独行动，不听编队的
bool avoiding           # 正在避让
float32 closest         # 离最近的邻机还有多远 m，外廓之间
string message          # 正在做什么，或者为什么这样
uint8 landing_phase     # 降落到第几步，见 uav_core/landing_controller.hpp
