## 参考了哪些资料

### 飞控、机型、仿真
| 内容 | 链接 |
| --- | --- |
| PX4 v1.18 | https://github.com/PX4/PX4-Autopilot/releases/tag/v1.18.0 |
| PX4 用机载电脑控制（offboard） | https://docs.px4.io/main/en/flight_modes/offboard.html |
| PX4 和 ROS 2 通信（uXRCE-DDS） | https://docs.px4.io/main/en/middleware/uxrce_dds.html |
| PX4 编译好的软件在环 | https://docs.px4.io/main/en/simulation/px4_sitl_prebuilt_packages.html |
| `px4_msgs` | https://github.com/PX4/px4_msgs/tree/release/1.18 |
| x500 的模型 | https://github.com/PX4/PX4-gazebo-models |
| 浙大 FAST 实验室的 250 mm 无人机，用的也是 PX4 | https://github.com/ZJU-FAST-Lab/Fast-Drone-250 |
| PX4 怎么判断落地，水平速度的限制在这里 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/land_detector/MulticopterLandDetector.cpp |
| PX4 上锁以后自动记陀螺仪的零偏 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/gyro_calibration/GyroCalibration.cpp |
| PX4 每种飞行模式要有什么才肯解锁 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/ModeUtil/mode_requirements.cpp |
| PX4 怎么接 Gazebo 的磁罗盘 | https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/simulation/gz_bridge/GZBridge.cpp |
| PX4 不用磁罗盘，用双天线 RTK 定向 | https://docs.px4.io/main/en/gps_compass/u-blox_f9p_heading |

### 算法
| 用在哪里 | 资料 | 链接 |
| --- | --- | --- |
| 换队形时谁去哪个位置，一起出发、同时到 | Turpin 等，CAPT: Concurrent assignment and planning of trajectories for multiple robots，IJRR，2014 | https://doi.org/10.1177/0278364913515307 |
| 两架之间、离障碍物的安全距离 | Wang 等，Safety Barrier Certificates for Collisions-Free Multirobot Systems，IEEE T-RO，2017 | https://doi.org/10.1109/TRO.2017.2659727 |
| 降落的强化学习 | Schulman 等，Proximal Policy Optimization Algorithms，2017 | https://arxiv.org/abs/1707.06347 |
| 大码套小码的停机坪标识 | Krogius 等，Flexible Layouts for Fiducial Tags，IROS，2019 | https://april.eecs.umich.edu/media/pdfs/krogius2019iros.pdf |
| 找人 | Ge 等，YOLOX: Exceeding YOLO Series in 2021 | https://arxiv.org/abs/2107.08430 |

这里都是照着思路自己写的，和论文里的不完全一样，没有用论文附带的代码。

### 测温的判据
| 内容 | 链接 |
| --- | --- |
| DL/T 664-2025《带电设备红外诊断应用规范》，现行 | https://hbba.sacinfo.org.cn/portal/download/2c4f5eb3c557739c122604a7156d8c76ec26e78c5d165369958644780eda0292 |
| DL/T 664-2016，旧版 | https://dbba.sacinfo.org.cn/portal/download/f2040535b61733d0c92d07630207f4830fa6d5ac791dec0c42232c7c3d5e3b26 |

用到了哪几条，见 [uav_perception](../uav_perception/README.md#判据)。

### 光伏
| 内容 | 链接 |
| --- | --- |
| IEC TS 62446-3:2017《光伏系统 测试、文件和维护要求 第 3 部分：红外热成像》，只看了公开的目录和前几页 | https://vde-verlag.de/iec-normen/preview-pdf/info_iects62446-3%7Bed1.0%7Den.pdf |
| 上面这份标准的几个数，别人的转述：差 10 K 去查、20 K 严重、辐照 600 W/m² 以上、风 5 m/s 以下 | https://developer.aliyun.com/article/1804223 |
| 上面这份标准的几个数，别人的转述：一个像素不大于 3 cm，一片电池至少 5 × 5 个像素 | https://www.sohu.com/a/1111835942_122545057 |
| GB/T 46924-2025《光伏电站无人机智能巡检要求》，只看了公开的信息页 | https://std.samr.gov.cn/gb/search/gbDetailed?id=F1590FB6B54DDF7DE05397BE0A0AE4F5 |
| 训练用的真的红外图 InfraredSolarModules，MIT 许可 | https://github.com/RaptorMaps/InfraredSolarModules |
| 这批图的论文：Millendorf 等，Infrared Solar Module Dataset for Anomaly Detection，ICLR 2020 workshop | https://ai4earthscience.github.io/iclr-2020-workshop/papers/ai4earth22.pdf |
| 别人在同一批图上的成绩，12 类 | https://arxiv.org/html/2503.02128v1 |
| 沿着一排组件低空飞着拍 | https://arxiv.org/abs/2202.01003 |

### 风机叶片
| 内容 | 链接 |
| --- | --- |
| 缺陷尺寸怎么分级：团体标准 T/GEIA《海上风电场无人机巡检技术规范》2023 年征求意见稿，只看到了搜索结果里的摘要 | https://www.ttbz.org.cn/upload/file/20230727/6382607360352142107403477.pdf |
| 要看哪几个面、照片重叠多少：NB/T 10593-2021《风电场无人机叶片检测技术规范》，只看到了搜索结果里的摘要 | https://www.zhulouren.com/gb80721.html |
| 从图上认叶片停在哪个角度 | https://arxiv.org/abs/2507.04922 |
| 叶片缺陷检测的综述 | https://www.sciengine.com/CJSI/doi/10.19650/j.cnki.cjsi.J2413145 |
| 离叶片多远拍，8 到 14 m 的例子 | http://jsjyywz.ijournals.cn/jsjyywz/article/pdf/20262036 |
| 一片叶片飞四趟、大约 100 张照片的例子 | https://insideunmannedsystems.com/the-future-of-drones-and-wind-power/ |

### 台风后的配网灾损
| 内容 | 链接 |
| --- | --- |
| 抢修顺序怎么排：《台风灾害中配电网故障抢修策略》，山东电力技术，2025 | https://epjournal.csee.org.cn/rc-pub/front/front-article/download/101741195/lowqualitypdf/台风灾害中配电网故障抢修策略.pdf |
| 先判断哪一段坏了，再用无人机找：南方电网、西安交通大学 | https://scholar.xjtu.edu.cn/zh/publications/research-on-distribution-network-damage-sensing-model-and-method-/ |
| 飓风后识别损伤、排抢修顺序 | https://arxiv.org/pdf/2606.29117 |
| 台风后用无人机巡 10 kV 线路的例子 | https://www.jouav.com/zh/news/%e5%a4%a7%e9%b9%8f%e5%ba%94%e6%80%a5%e5%8b%98%e7%81%be%ef%bc%8c%e5%8a%a9%e5%8a%9b%e5%8f%b0%e9%a3%8e%e5%90%8e%e7%94%b5%e5%8a%9b%e6%8a%a2%e4%bf%ae%e5%a4%8d%e7%94%b5.html |
| 歪超过 10 度算歪：美国专利 US 12723993 | https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12723993 |
| 直线杆塔倾斜率不超过 1%：DL/T 741—2010，《农村电气化》上的转述，没有看到原文 | https://www.ncdqh.com.cn/uploadfiles/qkhc/cover/201466152256797.pdf |
| 用无人机量电杆歪了多少 | https://par.nsf.gov//servlets/purl/10114064 |
| 用地面拍的照片量电杆歪了多少，平均差 1 度 | https://arxiv.org/pdf/2608.04061 |
| 灾后认杆子、导线的机载小网络 | https://par.nsf.gov/servlets/purl/10409983 |
| 语义分割加证据理论判断灾损，浙江电力，2023 | https://doaj.org/article/3c5cb4628b6c4fc0a2cc0ac994fb2882 |
| 《配电网抗冰抗风设计导则》征求意见稿 | https://ces.org.cn/res/ces/2605/d96d60129e91bd58bc9c04505b21d8ad.pdf |

配电线路电杆歪多少算一般、严重，没有查到标准原文，5 度、20 度是自己定的。

### 变电站
| 内容 | 链接 |
| --- | --- |
| 泄漏电流和投运时比不超过 20%，油位对照油温曲线，刀闸、开关的位置：团体标准 T/GDRA 14—2025《变电站足式机器人巡检技术导则》 | https://www.ttbz.org.cn/Home/PdfFileStreamGet/c3QsMTM4NjYx |
| 无人机不宜从变电站上空穿越：团体标准 T/GSEE 0003—2022，5.4.5 条 | https://www.ttbz.org.cn/Home/PdfFileStreamGet/c3QsNzQxMzY(eq) |
| 接头、刀闸、套管柱头的测温判据：DL/T 664-2025 | 见上面“测温的判据” |
| 无人机离 500 kV 母线 2.2 m、主变套管 2.1 m，算出来的安全距离 | https://search.napstic.cn/literature/periodical/010gdyjs202407038 |
| 无人机巡变电站的航线、电磁场 | https://search.napstic.cn/literature/periodical/010gydq202501020 |
| 变电站红外图像分析，中国电工技术学会团体标准征求意见稿 | https://ces.org.cn/res/ces/2307/2a5a96585871938e43a459882aef4b1d.pdf |
| SF6 压力低、闭锁以后怎么处理 | https://epjournal.csee.org.cn/article/id/0d79d757405916d8e0632b801bac73f6 |
| 指针表自动读数 | https://yqyb.cis.org.cn/yqyb/article/abstract/J1600507 |
| 同上，另一篇 | https://www.researching.cn/ArticlePdf/m00002/2020/57/10/101012.pdf |

SF6 压力的报警值、闭锁值，油温的限值，每台设备不一样，照铭牌填在站点配置里。

### 储能站
| 内容 | 链接 |
| --- | --- |
| 高温天气多测温，充放电时柜门要关好，冒烟起火先停运、疏散，不自己开舱门：团体标准 T/GXDLHY 0004—2025 | https://www.ttbz.org.cn/Home/PdfFileStreamGet/c3QsMTY1MDEz |
| 电芯 55 度或者每分钟升 1 度是二级预警，80 度或者每分钟升 3 度是一级预警：热失控预警团体标准征求意见稿 | https://www.ttbz.org.cn/upload/file/20251101/6389761392488542864999217.pdf |
| 上风侧、下风侧疏散 300 英尺，请无人机拍可见光和热像：纽约州 | https://www.dhses.ny.gov/system/files/documents/2023/11/bess.pdf |
| 至少隔离 150 英尺：萨克拉门托地区消防 | https://srfecc.ca.gov/files/fb47eaf4f/Battery+Energy+Storage+Systems.pdf |
| 白烟、灰烟会贴着地聚成云：美国消防管理局 | https://usfa.fema.gov/blog/responding-to-fires-that-include-energy-storage-systems-are-a-new-and-evolving-hazard |
| 从外面用热像仪看，不一定是舱里的真实温度：国际消防长协会 | https://portal.ct.gov/-/media/csc/3_petitions-medialibrary/petitions_medialibrary/mediapetitionnos1501-1600/pe1591/petitionersubmissions/international-association-of-fire-chiefs_iafc_response_ess_fires.pdf |
| 可以盯着看温度还升不升：凤凰城消防 | https://pilot.phoenix.gov/firesite/Documents/205.20A%20Battery%20Energy%20Storage%20Systems.pdf |
| 没有明火也要当成有爆炸危险：美国清洁电力协会 | https://portal.ct.gov/-/media/csc/3_petitions-medialibrary/petitions_medialibrary/mediapetitionnos1501-1600/pe1591/petitionersubmissions/acp_first-responders-guide-to-bess-incidents-62823.pdf |
| 2019 年亚利桑那州的爆炸：舱门飞出去，一名消防员被掀到 73 英尺外 | https://firehouse.com/21229214 |
| 热烟顺着风飘出去多远、升多高：升高多少和距离的 2/3 次方成正比（Briggs 的公式），用来认是哪个舱在冒烟：美国太平洋西北国家实验室 | https://mepas.pnnl.gov/mepas/formulations/air/4.0/4_11.html |
| 储能设备测温 | https://magazine.flir.com/innovate-and-inspire/issue4-april2025/battery-manufacturing-storage-randd |

舱体外面多热算异常、无人机要离多远，没有查到标准，是自己定的。
