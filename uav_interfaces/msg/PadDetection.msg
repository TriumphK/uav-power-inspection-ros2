# 向下的相机看到了停机坪的标识，已经换算到 map 里。header.stamp 是拍照的时间
std_msgs/Header header
uint8 id
geometry_msgs/Point position
float32 yaw
float32 sigma       # 水平方向大概差多少 m
uint8 tags          # 看到了几个码
float32 compute_ms  # 算了多久 ms
