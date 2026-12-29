# 给飞控的目标，每秒至少发 5 次。坐标系 map：x 朝东，y 朝北，z 朝上
# 位置、速度、加速度、航向的意思和 PX4 的 TrajectorySetpoint 一样，不用的填 NaN
std_msgs/Header header
bool arm        # true：解锁，听目标的；false：落地以后上锁
bool kill       # 立刻停桨，只在紧急时用
geometry_msgs/Vector3 position      # m
geometry_msgs/Vector3 velocity      # m/s，和位置一起给时是前馈
geometry_msgs/Vector3 acceleration  # m/s^2，前馈
float64 yaw         # rad
float64 yaw_rate    # rad/s
