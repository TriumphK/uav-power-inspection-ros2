## uav_sites
站点长什么样：线路、小室、光伏方阵、风机、馈线、变电站、储能站的尺寸，停机坪在哪里。仿真场景、障碍物地图、编队的尺寸、要看哪些设备，全部从这一份配置算出来，换一个站只改它。

| 配置 | 内容 |
| --- | --- |
| [line_220kv.yaml](config/line_220kv.yaml) | 室外：220 kV 双回线路，三基塔，18 串绝缘子，6 个停机坪，1 个会走的平台 |
| [power_station.yaml](config/power_station.yaml) | 室内：一层供电小室，六个房间，33 台设备，3 个停机坪，1 个会走的平台 |
| [solar_farm.yaml](config/solar_farm.yaml) | 室外：光伏方阵，6 排 12 个支架，672 块组件，370 kW，5 个停机坪，1 个会走的平台 |
| [wind_turbine.yaml](config/wind_turbine.yaml) | 室外：一台 1.5 MW 风机，叶轮直径 77 m，轮毂高 65 m，5 个停机坪，1 个会走的平台 |
| [feeder_10kv.yaml](config/feeder_10kv.yaml) | 室外：一条 10 kV 馈线，主干带两条支线，20 基杆，5 个开关，9 个台区 819 户，5 个停机坪，1 个会走的平台 |
| [substation_110kv.yaml](config/substation_110kv.yaml) | 室外：一座 110 kV 敞开式变电站，两回进线、两台主变，48 处接头，20 块表，5 个停机坪，1 个会走的平台 |
| [storage_station.yaml](config/storage_station.yaml) | 室外：一座预制舱式储能站，12 个电池舱、3 台一体舱，5 个停机坪，1 个会走的平台 |

都是编出来的演示站点，尺寸按常见的取，不是哪一个真的站。

### 换成自己的线路
复制一份 `line_220kv.yaml`，改这几样：
- `towers`：每基塔的坐标和走向。`map` 的原点选在起飞的地方，x 沿线路
- `tower`、`string`、`conductor`：塔型、绝缘子串、弧垂，照图纸填
- `keep`：无人机离导线、塔身至少多远。**按线路的电压等级和当地规程填**，配置里的 4 m、2.5 m 只是仿真用的
- `standoff`、`stop_before`、`closeup`：编队离线路多远、停在塔前面多远、抵近到多远
- `pads`：停机坪的位置，编号和打印出来的[标识](../uav_landing/doc/make_pad.md)一致

### 换成自己的小室
复制一份 `power_station.yaml`：
- `rooms`：每个房间的范围、门在哪里、做哪些检查、柜子从哪里排起、几台、多大
- `normal`：运行方式，哪些柜子现在应该是分闸的
- 柜面不一样时，在 [panels.py](uav_sites/panels.py) 里加一种：标识牌、指示灯、旋钮各在哪里
- 只能写长方形的房间、朝东西南北四个方向的柜子。更复杂的，直接写一个 `Site` 类，给出 `map()`、`rooms`、`views()` 就行

### 换成自己的光伏方阵
复制一份 `solar_farm.yaml`：
- `module`、`table`：组件多大、一串几块、倾角、离地多高，照铭牌和图纸填。支架上下两排组件、板面朝南
- `rows`、`tables`、`row_pitch`、`origin`：几排、一排几个支架、排距、第一个支架在哪里。x 朝东，y 朝北
- `distance`、`closeup`：扫描、抵近时相机离板面多远。先算一下红外一个像素多大：离 9.5 m、视角 50 度、320 个像素时是 2.8 cm，IEC TS 62446-3 建议不大于 3 cm

### 换成自己的风机
复制一份 `wind_turbine.yaml`：
- `tower`、`hub`、`nacelle`：塔筒、轮毂、机舱的尺寸
- `blade`：叶根、叶尖离轮毂中心多远，几个截面的弦长、相对厚度、扭角，停机时的桨距角。没有图纸时量几个地方的宽度也行，差 10% 以内不影响
- `blade` 里的 `marks`：编号、接闪器在哪里。识别时整个落在里面的不当成缺陷，伸到外面的照样报
- `scada`：每次去之前改成风机自己报的机头朝向、第一片叶片停在哪里
- `keep`：离叶片、塔筒至少多远，**以风场的规程为准**，配置里的 3 m 只是仿真用的

### 换成自己的馈线
复制一份 `feeder_10kv.yaml`：
- `lines`：主干、支线的拐点，每一段分几档，支线从哪一基接出来。杆号自动排：主干 K1、K2……。每基杆的坐标都知道时，一档一个拐点地写最准，**坐标差 1 m 以内**才对得上
- `switches`、`districts`：开关在哪几基，每个台区多少户，排抢修顺序用
- `pole`、`wire`：杆高、横担、弧垂，照图纸填
- `repair`：每一种问题要修多久，换成本单位的。`look` 是没看清的派人去看一处要多久
- `keep`、`patrol`：离导线多远、飞多高。台风过后杆子会歪、树会倒在线上，要留得多一些

### 换成自己的变电站
复制一份 `substation_110kv.yaml`：
- `bays`、`rows`：几个间隔、每种间隔里的设备从哪里排到哪里，开关现在应该合着还是分着
- `height`、`porcelain`、`switch`、`transformer`：设备的尺寸。`porcelain` 是瓷柱从多高到多高、多粗，对准画面用，要准到几厘米
- `meters`：每种表的量程、从哪个角度开始、一共转多少度、表盘多大
- `sf6`、`leak`、`oil`、`level`：铭牌上的报警值、投运时的泄漏电流、油位和油温的关系
- `keep`：离带电的设备至少多远，**照电压等级和当地规程填**
- 只做了这一种接线。双母线、GIS、半高型的，要在 [yard.py](uav_sites/yard.py) 里改

### 换成自己的储能站
复制一份 `storage_station.yaml`：
- `rows`、`skids`：电池舱、一体舱排在哪里，一排几个、隔多远。长边要朝南北
- `cabin`：舱多大，门有几扇、多宽，液冷机组在哪一头。对准画面、看门都靠它，要准到几厘米
- `danger`：出了险情，无人机、人离多远，**按站里的应急预案填**
- `fence`：电子围栏。四面都要比最外面的舱多出 `away` 再加 3 m：不够的话，哪个舱出了事，警戒范围会顶到围栏上，围出死角，在里面的无人机飞不出来

改完检查一下，再启动仿真看看：

```bash
ros2 run uav_sites site_map.py 自己的配置.yaml
ros2 launch uav_simu gz_world_launch.py site:=自己的配置.yaml scene:=自己的场景.yaml model:=fast250
```

场景文件写哪里有缺陷、哪里热，照 `uav_simu/config/*_scene.yaml` 写，没有就写一行 `ambient: 25.0`，小室再加一行 `cabinet: 27.5`，线路再加一行 `conductor: 24.0`，光伏再加辐照和组件的温度，风机再加叶片真的停在哪里，变电站再加每个间隔的温度和每块表的读数，储能站再加各处正常的温度。
