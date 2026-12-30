## uav_interfaces
消息、服务和动作。每个字段的意思写在文件里，用 `ros2 interface show uav_interfaces/msg/UavState` 看。

### 消息

| 消息 | 话题 | 作用 |
| --- | --- | --- |
| [Setpoint](msg/Setpoint.msg) | `/uavN/autopilot/setpoint` | 给飞控的目标：位置、速度、加速度、航向，不用的填 NaN |
| [AutopilotState](msg/AutopilotState.msg) | `/uavN/autopilot/state` | 飞控的状态：解锁、听不听机载电脑的、在不在地上、电量 |
| [UavState](msg/UavState.msg) | `/fleet/states` | 每架报告自己：在做什么、在哪里、多快、电量。避碰、编队管理、界面都用它 |
| [FormationReference](msg/FormationReference.msg) | `/fleet/reference` | 编队的目标：走到哪了、每架该在哪里。[FormationSlot](msg/FormationSlot.msg) 是其中一架的 |
| [LandingPad](msg/LandingPad.msg) | `/pads` | 停机坪在哪里。会走的平台不停地发自己的位置 |
| [PadDetection](msg/PadDetection.msg) | `/uavN/pad_detection` | 向下的相机看到了标识，已经换算到 `map` |
| [InspectionResult](msg/InspectionResult.msg) | `/inspection/results` | 一条巡检结论 |
| [Waypoint](msg/Waypoint.msg) | | 航点：位置、朝向、停多久 |

### 服务和动作

| 名字 | 类型 | 作用 |
| --- | --- | --- |
| `/fleet/command` | [FleetCommand](srv/FleetCommand.srv) | 指挥整个编队：排队形、走、停、换队形、解散返航 |
| `/uavN/command` | [UavCommand](srv/UavCommand.srv) | 单独指挥一架：起飞、去一个点、停、归队、降落、返航、紧急停桨 |
| `/uavN/fly_path` | [FlyPath](action/FlyPath.action) | 让一架自己飞一段，在编队里就先脱队，做完可以自己归队 |
| `/uavN/inspect` | [Inspect](srv/Inspect.srv) | 让一架看一看面前的设备，机载电脑当场算完再答复 |
| `/uavN/scan` | [Scan](srv/Scan.srv) | 让一架边飞边看，停下来时答复这一路看到了什么 |

坐标系都是 `map`：x 沿线路（或者走廊；光伏场站是朝东），y 朝左，z 朝上，单位 m；航向从 x 轴逆时针，单位 rad。
