"""站点：线路、供电小室、光伏方阵、风机、馈线、变电站、储能站长什么样，停机坪在哪里。仿真场景、规划、巡检任务都从这里取。"""
from uav_sites.site import Pad, WorldMap, load_site  # noqa: F401
from uav_sites.feeder import FeederSite, Pole, Span  # noqa: F401
from uav_sites.line import LineSite, StringPoint, Tower  # noqa: F401
from uav_sites.solar import Module, SolarSite, Table  # noqa: F401
from uav_sites.station import Cabinet, Room, StationSite  # noqa: F401
from uav_sites.storage import StorageSite  # noqa: F401
from uav_sites.turbine import Rotor, TurbineSite  # noqa: F401
from uav_sites.yard import Bay, Device, Joint, Meter, Stop, YardSite  # noqa: F401
