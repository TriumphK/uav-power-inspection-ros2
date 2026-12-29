# 飞控的状态，PX4 和内置飞控都换算成这个
std_msgs/Header header
bool ready      # 定位、传感器正常，可以解锁
bool armed      # 已解锁
bool offboard   # 正在听机载电脑的
bool landed     # 在地上
float32 battery # 剩余电量，0 到 1
string message  # 有问题时写原因
