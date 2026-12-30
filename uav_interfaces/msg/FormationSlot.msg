# 编队管理给一架无人机算好的目标
uint8 id
bool joining        # 还没进队，先到自己位置的后面等着
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
float32 yaw
