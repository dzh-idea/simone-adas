# 技术参考与来源边界

本工程以参赛者保留的 C++ 文件为起点，保留航点生成路线、逐帧读取、路径跟踪、障碍物决策、车辆控制和评测的工作流程。拆分后的控制器、规划器与离线测试属于本次工程重构。下列外部项目用于审查接口与算法思路。链接固定到审阅的提交，页面型文档为在线版本。第三方的分数或测试结果不作为本项目证据。评分依据单列于[规则索引](rules.md)。

## SimOne 接口与历史样例

| 资料 | 读取内容 | 工程处理 |
|---|---|---|
| [SimOne 调用示例](https://simone-docs.51sim.com/20_Developer_Manual/12_Call_Example/) · [ADAS](https://simone-docs.51sim.com/20_Developer_Manual/12_Call_Example/12_1_algorithm-examples/12_1_1_adas-algorithm-example/) | ADAS 目录列出 ACC、AEB、LKA、AVP 及评测示例。LKA 以车道中心线循迹；ACC 使用同车道前车、TTC 和纵向反馈；示例还给出连续用例清理和评测生命周期。 | 保留路线和帧循环，独立识别数据失效。对净距和正闭合速度计算 TTC，检查零速、重叠、量程及油刹冲突。坡道与弯道另有限制。 |
| [Autopilot 示例](https://simone-docs.51sim.com/20_Developer_Manual/12_Call_Example/12_1_algorithm-examples/12_1_2_autopilot-algorithm-example/) | CurveSample 用道路序列选后继。LimitChangeLaneSample 绕固定车道上一个障碍构造折线。TrafficLightSample 按路线关联灯、停止线和后继，采用固定制动距离。 | 只把它们用作接口示范。变道依据车道许可与前后间隙，停车根据实际速度及车头余距。 |
| [C++ API 总览](https://simone-docs.51sim.com/en/api/cpp/index.html) | Sensor、HDMap、PNC、Evaluation 和 Service 模块职责，GPS、障碍物、控制、灯态等结构。 | [连接说明](simone.md)按可获得的声明说明编译条件。历史 SDK 的签名和 ABI 仍须由该赛段分发件确认。 |
| [Gitee Open Sim-One 组织](https://gitee.com/OpenSimOne) · [历史项目 README](https://gitee.com/pxu2020/OpenSimOne/blob/release-gitee/README.md) | 检索 SimOneAPI、ADAS、工创赛智能网联汽车、变道及停止线。该说明将接口和内核分为不同模块，原 SimOneAPI 链接此次无法取得可核对的同届实现。 | 不据 README 推断 2025 NEVC 版本或许可。Gitee 资料仅作历史线索，未采用其中代码。 |

官方文档与 SDK 分开核查。网页提供的示例描述不能替代原赛包中的源文件。省赛本地 `LKASample.cpp` 有两参数转向调用、地图与逐帧循迹骨架，和参赛文件都依赖缺失的原版 `UtilDriver.h`。没有材料证明该样例与某个公开版本完全一致。

### 旧版公开 SimOne 样例

[Micuks/AutoPilot](https://github.com/Micuks/AutoPilot/tree/f92f5415ddcbb3b5731fc70b585628ad6bb6ec25) 基于更早的 SimOneNetAPI / SimOneSM 接口。所查快照未见项目级许可。以下只对照算法、函数签名和缺陷，未引入其源码、头文件或运行库。

* [LKA 主循环](https://github.com/Micuks/AutoPilot/blob/f92f5415ddcbb3b5731fc70b585628ad6bb6ec25/Workshop/LKA/src/LKASample.cpp) 与 [UtilDriver.h](https://github.com/Micuks/AutoPilot/blob/f92f5415ddcbb3b5731fc70b585628ad6bb6ec25/include/util/UtilDriver.h) 使用两参数 `calculateSteering`。从最近离散点顺序找到距离至少为 max(3 m, 0.8 s × 车速) 的预瞄点，末端用最后一点。几何关系是纯追踪，轴距按 2.85 m，角度经负号与 36/(7π) 比例转换。原参赛文件调用后又乘 1.5。该公开实现只能说明一种可能的控制律，无法证明原依赖的参数或转向标定。本次 LKA 使用横向误差 PID 反馈、航向阻尼和曲率前馈，限定前轮转角及变化率，再在适配层换算为平台转向量。
* [AEB 样例](https://github.com/Micuks/AutoPilot/blob/f92f5415ddcbb3b5731fc70b585628ad6bb6ec25/Workshop/AEB/src/AEBSample.cpp) 以世界 X 方向速度和位置差估计风险，再以加速度控制。沿 X 的直路可演示相对速度与停车距离的关系。任意旋转道路上投影会失真，取绝对值还会混淆远离与接近。本工程在路径切向投影，横穿检测独立处理。
* [AVP 示例 v2.0，YejingWang，2020-12-24](https://github.com/Micuks/AutoPilot/blob/f92f5415ddcbb3b5731fc70b585628ad6bb6ec25/Workshop/AVP/src/main.cpp) 按车位多边形内是否有目标中心选位，状态包括前进、制停、逆行、等待、驶出。仅演示垂直车位，直接取首个候选，没有空列表保护，等待使用系统时钟且设为 3 s。竞赛 APA 还需平行车位、车身边界检查、停稳至少 10 s 和到达驶出终点。详见[泊车设计](parking.md)。

## 同届 C++ 项目审阅

[D-Zed-529/simone-autodrive-competition](https://github.com/D-Zed-529/simone-autodrive-competition/tree/7ea2611b3d93631da4833a556a0d848017a38175)，提交 `7ea2611b3d93631da4833a556a0d848017a38175`。[项目许可证](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/LICENSE) 为 MIT，Copyright (c) 2026 simone-autodrive-competition。若后续引入该项目代码或实质部分，需要保留其版权和许可文本。SDK 文件有独立的 51WORLD 权利声明，不随上层代码一并按 MIT 分发。

| 审阅位置 | 有用的方法 | 已发现的限制与本项目处理 |
|---|---|---|
| [PerceptionUtils.cpp · 前方目标](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/perception/PerceptionUtils.cpp#L299-L333) | 在同车道检查沿路 s 与横向中心差，再找近车，返回是否找到。 | 仅筛当前车道 ID 会漏掉跨段前车。另一个方向筛选函数[第 96–102 行](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/perception/PerceptionUtils.cpp#L96-L102) 用主车坐标构造目标，距离可能为零。本工程使用统一路径投影、车身投影半宽和有向速度，空列表不会产生目标索引。 |
| [PerceptionUtils.cpp · 标志](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/perception/PerceptionUtils.cpp#L441-L539) | 读取地图标志类型和值，km/h 换算 m/s。 | 先找最近任意标志再判限速，近处其他牌可能遮蔽有效限速。另有长路线特化分支。这里将速度限制及前方限速点作为道路输入，根据减速能力反推允许速度。 |
| [DecisionUtils.cpp · 换道](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/decision/DecisionUtils.cpp#L35-L108) | 候选邻道检查 driving 类型和虚线，用区域占用约束变道。 | 在该函数中 s、t 未赋值就被用于构造区域。[另一段判定](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/decision/DecisionUtils.cpp#L384-L408) 用逻辑或连接多个“不等于”，不能排除实线。本工程区分左右许可，检查目标车道前后车辆的预测占用，信号准备后再变道。 |
| [DecisionUtils.cpp · 停止线及出口](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/decision/DecisionUtils.cpp#L225-L345) | 分有灯、无灯两类查询停止线，按出口车道判断拥堵。 | 有灯分支未先检查横道列表是否为空，后继搜索假设路线还有两个元素。这里使用车头到线距离、交通冲突及出口空间约束，区分未知灯态和无灯。 |
| [PathUtils.cpp · 局部轨迹](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/planning/PathUtils.cpp#L219-L261) · [拼接调用](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/app/autodrive.cpp#L554-L573) | 投影目标车道并估计端点切线，局部变道后再接全局路径。 | 仅用目标点和终点重新求路可能丢失中间点。[前向截取](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/planning/PathUtils.cpp#L502-L509) 允许索引等于容器长度。本工程在保留全局路线的前提下叠加平滑横向位移。 |
| [UtilDriver.h](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/util/UtilDriver.h) · [主循环](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/Impl/app/autodrive.cpp#L1002-L1108) | 四参数转向函数用近远两个预瞄点获取航向差。 | 其转向增益、加速度控制和旧样例不同。主循环还按用例名修改终点、油门和时序。本工程不接收用例编号作为决策依据。 |

[同届仓库所附接口声明](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/include/Service/SimOneIOStruct.h#L143-L186) 给出百分比油门及制动为 [0,1]，百分比转向为 [−1,1]，左负右正。速度或加速度油门模式会忽略单独的制动输入，不能和百分比油刹混用。[时间戳声明](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/include/Service/SimOneIOStruct.h#L44-L48) 标为毫秒。核对这些字段不代表获准再分发相关文件，也不代表该提交中的 SDK 与本机比赛版一致。

其他同名检索结果也已筛查。[PandaFixLe/car-sim](https://github.com/PandaFixLe/car-sim/tree/a767664e04e27c0e6c80083dd966427e100bd2ff) 在所查提交只有简介。[另一工训赛项仓库的 test.py](https://github.com/cherry329720/automatic-driving-technique/blob/e14b83faa6ba81bdf21a945f46bf6236411c3f1c/test.py) 仅生成数列。两者均未用作实现依据。

## 算法源码比较

以下资料各自运行在不同的车辆模型或中间件上。这里对照算法条件和失效模式，未把这些项目加入构建依赖。

| 来源及许可 | 源码观察 | 对本工程的取舍 |
|---|---|---|
| Atsushi Sakai 等，PythonRobotics，[MIT](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/LICENSE) | [pure_pursuit.py](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathTracking/pure_pursuit/pure_pursuit.py#L95-L151) 按后轴位置与速度寻找预瞄点，控制前轮角并限幅。[Frenet 轨迹规划](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/FrenetOptimalTrajectory/frenet_optimal_trajectory.py#L398-L485) 从多项式候选中按加加速度、时间、偏移等代价筛选，检查速度、加速度、曲率及圆形碰撞。 | 纯追踪仅作历史算法比较。本次道路横向采用 PID 闭环。换道用五次平滑过渡，交通风险检测考虑目标尺寸和未来占用。没有声称实现完整的 Frenet 候选集优化。 |
| Edouard Leurent / Farama Foundation，HighwayEnv，[MIT](https://github.com/Farama-Foundation/HighwayEnv/blob/e5fb571a1bccc827a1b8081adab8cdcbdb69fa70/LICENSE) | [behavior.py](https://github.com/Farama-Foundation/HighwayEnv/blob/e5fb571a1bccc827a1b8081adab8cdcbdb69fa70/highway_env/vehicle/behavior.py#L150-L319) 的 IDM 用速度及相对速度选时距，MOBIL 先检查变道给后车造成的减速，再比较收益。 | 在跟车反馈之外，独立检查闭合速度和制动距离。变道用可观测间隙及速度预测，不假设能获得其他车辆的驾驶意图或内部模型。 |
| Apollo Authors，[Apache-2.0](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/LICENSE) | [lane_change_path.cc](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/planning/tasks/lane_change_path/lane_change_path.cc#L286-L380) 把障碍轮廓投到参考线，按前后相对速度与方向调整净距并使用滞回。[crosswalk.cc](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/planning/traffic_rules/crosswalk/crosswalk.cc#L263-L400) 结合扩展横道、目标类型、时空交叉及速度方向决定停车。 | Apollo 依赖地图多边形、预测模块与完整规划上下文。此处以路径坐标和短时运动预测近似冲突，使用清空等待时间。缺少完整地图或预测时不能推断所有意图。 |
| CARLA，Computer Vision Center (CVC) / UAB，[MIT](https://github.com/carla-simulator/carla/blob/3e446dd2bf03bcf1b21d934a46e8af2b42a5050b/LICENSE) | [behavior_agent.py](https://github.com/carla-simulator/carla/blob/3e446dd2bf03bcf1b21d934a46e8af2b42a5050b/PythonAPI/carla/agents/navigation/behavior_agent.py#L224-L348) 在限速下跟车，按红灯、行人和车辆处理风险，减去包围盒近似车距。TTC 分母强制不小于 1 m/s。 | 对不接近目标强制设置正闭合速度会产生有限 TTC。这里分开处理已重叠、不接近和正闭合，统一仲裁最终油门与制动。 |

## 虚拟传感器、坐标转换及 PID

### 对接时要确认的量

[SimOne Sensor API](https://simone-docs.51sim.com/en/20_Developer_Manual/08_API_Function_Support/08_2_SensorAPI/index.html)区分目标级相机、毫米波雷达与定位数据。目标级相机可以直接提供结构化目标及[检测到的车道线](https://simone-docs.51sim.com/api/cpp/sensor/lane_info/)。本工程讨论的相机输入是这类观测，不代表已经从 RGB 像素识别出车道或交通标志。融合层输入协议见 [Sensors](../include/adas/types.hpp) 和 [Sensing](../include/adas/sensing.hpp)。

* **车体与地图**。以主车后轴为原点，车体 X 向前、Y 向左。将传感器坐标变换到车体坐标时先使用安装角和安装偏移。相机检测中的世界位置需减去后轴位置再旋回车体轴，不能再次叠加安装偏移。速度向量不能加位置平移量。对相对速度和绝对速度要分别核对主车运动补偿。若拿到的是相机光学坐标或图像像素，还需核对[内外参、轴向和图像投影](https://simone-docs.51sim.com/07_advanced-simulation-workflows/7.6_synthetic-data-generation/sensor-dump-annotation-dataset/)。
* **相机速度单位存在冲突**。[Sensor API 概览](https://simone-docs.51sim.com/en/20_Developer_Manual/08_API_Function_Support/08_2_SensorAPI/index.html)对目标检测条目的速度列出 km/h，[C++ 字段参考](https://simone-docs.51sim.com/en/SimOneCpp/struct_sim_one___data___sensor_detections___entry/index.html)却将同一 `velX` 解释为世界坐标下的 m/s。该届参考头文件的注释未给这个字段的单位。建议联调时用一辆恒速车，比较时间对齐的世界位置差分、速度读数以及除以 3.6 后的候选值。固定单位后再测 TTC。
* **雷达、IMU 和车速**。API 概览将毫米波雷达位置及速度置于雷达坐标，`rangeRate` 只反映径向分量。[IMU 结构](https://simone-docs.51sim.com/SimOneCpp/struct_sim_one___data___i_m_u/index.html)的偏航角速度为 rad/s，定位与轮速输入按 m/s 校验。推荐以静止路标、同速前车和匀速弯道分别核对相对速度符号、时间戳及转向方向。对缺帧和异步数据另测，避免将过期目标当作当前帧。

本工程在 [sensing.cpp](../src/sensing.cpp) 中对车道边界做异常点筛选和加权拟合，通过车速与偏航角速度预测横向偏差、航向差，再用当帧可信观测校正。障碍物经时延补偿转到共同的世界坐标，以空间距离、速度差和类型匹配，保留未匹配雷达目标。目标融合使用分量权重，避免给突发切入再增加跨帧平滑延迟。

### 实际源码审阅

| 来源及许可 | 方法与输入 | 对本工程的取舍 |
|---|---|---|
| Apollo，[Apache-2.0](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/LICENSE) | [Denseline 后处理](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/perception/lane_detection/lib/postprocessor/denseline/denseline_lane_postprocessor.cc#L107-L130) 从图像点、内参、相机高度与俯仰角恢复相机坐标，再[拟合多项式及转换横向正负号](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/perception/lane_detection/lib/postprocessor/denseline/denseline_lane_postprocessor.cc#L710-L748)。 | 区分相机检测坐标和车体轴。虚拟车道线输入已为结构化数据，不能直接照搬像素投影步骤。需检查线点数量、左右边线一致性和拟合范围。 |
| Apollo，多传感器融合，同上 | [雷达和相机匹配](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/perception/multi_sensor_fusion/fusion/data_association/hm_data_association/track_object_distance.cc#L517-L597) 将雷达目标投影到图像，结合包围框尺寸、位置及速度相似度。[运动估计](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/perception/multi_sensor_fusion/fusion/data_fusion/motion_fusion/kalman_motion_fusion/kalman_motion_fusion.cc#L219-L317) 按时间差预测，按观测不确定度校正。 | 该方案依赖相机模型、时标、目标轨迹和协方差。这里在统一的平面坐标上处理目标及车道信息，不声称复现 Apollo 的三维投影或完整卡尔曼跟踪。 |
| ROS robot_localization，[BSD 条款](https://github.com/cra-ros-pkg/robot_localization/blob/b1e373177cc8190f2a424243a73a1023c882140f/LICENSE) | [ros_filter.cpp](https://github.com/cra-ros-pkg/robot_localization/blob/b1e373177cc8190f2a424243a73a1023c882140f/src/ros_filter.cpp#L2957-L3069) 对惯性数据查坐标变换并处理重力，[速度数据](https://github.com/cra-ros-pkg/robot_localization/blob/b1e373177cc8190f2a424243a73a1023c882140f/src/ros_filter.cpp#L3676-L3694) 使用旋转和杆臂补偿。[ekf.cpp](https://github.com/cra-ros-pkg/robot_localization/blob/b1e373177cc8190f2a424243a73a1023c882140f/src/ekf.cpp#L166-L209) 将角残差归一，按马氏距离做观测门限和协方差更新。 | 对照时间同步、角度环绕和观测有效性。控制只需局部平面误差与短时运动信息，无需引入 ROS、完整三维状态估计或其依赖。 |
| CARLA，[MIT](https://github.com/carla-simulator/carla/blob/3e446dd2bf03bcf1b21d934a46e8af2b42a5050b/LICENSE) | [PIDLateralController](https://github.com/carla-simulator/carla/blob/3e446dd2bf03bcf1b21d934a46e8af2b42a5050b/PythonAPI/carla/agents/navigation/controller.py#L174-L259) 用车头方向与目标点向量的有符号夹角构造误差，在有限历史窗口计算 PID 并裁切转向。 | 目标点夹角受前视距离影响。这里直接控制横向距离误差，另计航向差和弯道曲率，使用相邻仿真时间的实际差值。 |
| Apollo，控制器，Apache-2.0 | [PIDController](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/control/control_component/controller_task_base/common/pid_controller.cc#L26-L73) 检查时间步、首次微分、积分保持与饱和，并可重置状态。 | 本工程独立实现限幅积分、滤波微分与转角速率约束。横向误差的项目目标为 RMSE ≤ 0.15 m、绝对峰值 ≤ 0.30 m，需与规则表 8 的 0.5 m 量级分开报告。 |

## 复查入口

* [路径和投影](../src/route.cpp)、[交通与目标](../src/traffic.cpp)、[变道](../src/maneuver.cpp)、[驾驶控制](../src/driver.cpp)、[泊车](../src/parking.cpp)。
* [逐项验收](scenario-matrix.md)区分历史截图、离线回归、SDK 构建和平台实测。公开源码审阅、接口头文件检查、离线测试各自只能回答对应的一类问题。
