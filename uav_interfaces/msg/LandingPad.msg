# 停机坪。会走的平台不停地发布自己的位置
std_msgs/Header header
string name
uint8 id            # 标识的编号：0 到 49 是固定的，50 到 63 是会走的
bool moving
geometry_msgs/Point position    # 坪面中心
geometry_msgs/Vector3 velocity
float32 yaw
float32 size        # 标识的边长，含白边 m
