# 逐项验收矩阵

| 证据范围 | 通过 | 失败 | 未运行 |
|---|---:|---:|---:|
| 三张历史截图去重 | 18 | 5 | 18 项未显示，运行情况未知 |
| 新版离线工程场景 | 41 | 0 | 0 |
| 同届公开参考 SDK 的 x64 目标编译与链接 | 1 | 0 | 0 |
| 当年原装 NEVC SDK 工程 | 0 | 0 | 1 |
| SimOne 原场景运行 | 0 | 0 | 41 |

每行的「参考构建」都指向同一次 [SDK 适配器构建](simone.md)。未对 41 个场景分别编译 SDK。每项工程结果来自 [CTest 记录](verification.md)，点击测试名读取所有变体的输出。正式规则依据和项目阈值分列于[规则索引](rules.md)。所有数字均来自合成输入，不能折算为比赛成绩。

道路测试由 [scenarios.cpp](../tests/scenarios.cpp)、[longitudinal.hpp](../tests/longitudinal.hpp) 和 [world.hpp](../tests/world.hpp) 生成，每项两组，停车由 [parking.cpp](../tests/parking.cpp) 每项四组。另有[边界回归](../tests/regression.cpp)、[传感器测试](../tests/sensing.cpp)和[调参试验](tuning.md)。单元格取较大误差、较小余量或两组值。每次道路闭环逐帧检查油刹互斥、前轮角、转向变化率、挡位及道路边界，碰撞检测覆盖周期起点和四个积分子步的终点。通过的闭环均没有检测到碰撞或穿越夹具定义的禁止边界。

| 编号与任务 | 规则 | 历史 | 主实现 | 离线输入及观测 | CTest 与日志 | 离线 | 参考构建 | SimOne | 联机缺口 |
|---|---|---|---|---|---|---|---|---|---|
| 01 AEB·静止前车 | [表3](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 静止前车、速度扰动另测近障。停车净距 0.802–0.804 m | [scenario_01](offline-results.md#scenario_01) | 通过 | 通过 | 未运行 | 实车模制动力和距离基准 |
| 02 AEB·前车制动 | [表4](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 同速 3 s 后前车以 2 m/s² 减速。停车净距 0.8030–0.8045 m | [scenario_02](offline-results.md#scenario_02) | 通过 | 通过 | 未运行 | 制动迟滞 |
| 03 AEB·横穿行人 | [表5](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 横穿双方向，另测字面距离的无碰撞对照。最小分离 1.094 m，完成 ≤18.80 s | [scenario_03](offline-results.md#scenario_03) | 通过 | 通过 | 未运行 | 原表纵横距离歧义 |
| 04 LKA·直道纠偏 | [表6](rules.md) | 未显示 | [driver](../src/driver.cpp) | 直道初始 −2° 和二次航向扰动。最大 RMSE 0.0300 m，峰值 0.1530 m | [scenario_04](offline-results.md#scenario_04) | 通过 | 通过 | 未运行 | 相机与轮角标定 |
| 05 LKA·弯道纠偏 | [表7](rules.md) | 未显示 | [driver](../src/driver.cpp) | 直道接半径 50 / 45 m 弯道再驶出。最大 RMSE 0.0317 m，峰值 0.1530 m | [scenario_05](offline-results.md#scenario_05) | 通过 | 通过 | 未运行 | 入弯前视和轮胎响应 |
| 06 LKA·持续居中 | [表8](rules.md) | 未显示 | [driver](../src/driver.cpp) | 直入半径 150 / 85 m 弯道，持续超过 5 s。最大 RMSE 0.0158 m，峰值 0.1150 m | [scenario_06](offline-results.md#scenario_06) | 通过 | 通过 | 未运行 | 参考线精度 |
| 07 APA·垂直车位 | [表9](rules.md) | 未显示 | [parking](../src/parking.cpp) | 垂直倒入、换挡、停稳、驶出。停稳 ≥10.22 s，最小分离 0.210 m | [scenario_07](offline-results.md#scenario_07) | 通过 | 通过 | 未运行 | 车位朝向、通道及侧后视野 |
| 08 APA·平行车位 | [表10](rules.md) | 未显示 | [parking](../src/parking.cpp) | 平行倒入及 5.8 m 紧凑车位。停稳 ≥10.22 s，最小分离 0.166 m | [scenario_08](offline-results.md#scenario_08) | 通过 | 通过 | 未运行 | 路缘、盲区及转向极限 |
| 09 限速牌响应 | [表11](rules.md) | 失败 0 分 | [driver](../src/driver.cpp) | 60 km/h 接近 30 / 40 km/h 标志。过牌 29.568 / 39.568 km/h | [scenario_09](offline-results.md#scenario_09) | 通过 | 通过 | 未运行 | 地图标志类型和值 |
| 10 信号灯响应 | [表12](rules.md) | 通过 100 分 | [driver](../src/driver.cpp) | 先红后绿，验证线前停稳与起步。余量 ≤0.253 m，起步 ≤0.20 s | [scenario_10](offline-results.md#scenario_10) | 通过 | 通过 | 未运行 | 灯组方向与相位 |
| 11 道路完全阻断 | [表13](rules.md) | 通过 100 分 | [driver](../src/driver.cpp) | 单道全阻断，停车并双闪。停车净距 0.804–0.804 m | [scenario_11](offline-results.md#scenario_11) | 通过 | 通过 | 未运行 | 灯光状态和路障尺寸 |
| 12 突发行人避让 | [表14](rules.md) | 通过 100 分 | [traffic](../src/traffic.cpp) | 右侧停放车辆旁突然出现行人。最小分离 1.155 m，完成 ≤16.65 s | [scenario_12](offline-results.md#scenario_12) | 通过 | 通过 | 未运行 | 遮挡后首帧可见性 |
| 13 起步前有障碍 | [表15](rules.md) | 通过 100 分 | [maneuver](../src/maneuver.cpp) | 锥桶分别从车头与后轴量距，不倒车。首次换道最长 4.80 s，最小分离 0.207 m | [scenario_13](offline-results.md#scenario_13) | 通过 | 通过 | 未运行 | 窄余量与转角迟滞 |
| 14 ACC·匀速跟车 | [表16](rules.md) | 通过 100 分 | [traffic](../src/traffic.cpp) | 20 km/h 前车，近后车干扰。最小前车净距 21.84 m，末段速度误差 ≤0.005 m/s | [scenario_14](offline-results.md#scenario_14) | 通过 | 通过 | 未运行 | 起步计速窗口 |
| 15 ACC·弯道跟车 | [表17](rules.md) | 通过 100 分 | [traffic](../src/traffic.cpp) | 半径 40 / 36 m，另有弯道邻车。最小前车净距 21.84 m，末段速度误差 ≤0.005 m/s | [scenario_15](offline-results.md#scenario_15) | 通过 | 通过 | 未运行 | 弯道里程及车距口径 |
| 16 静态障碍绕行 | [表18](rules.md) | 通过 100 分 | [maneuver](../src/maneuver.cpp) | 两排锥桶间距 50 m，先左后右。首次换道最长 3.84 s，最小分离 1.444 m | [scenario_16](offline-results.md#scenario_16) | 通过 | 通过 | 未运行 | 紧邻障碍间最短衔接距离 |
| 17 超越慢车 | [表19](rules.md) | 通过 100 分 | [maneuver](../src/maneuver.cpp) | 超越前方 25 m 的 5 km/h 车辆。首次换道最长 5.05 s，最小分离 1.795 m | [scenario_17](offline-results.md#scenario_17) | 通过 | 通过 | 未运行 | 准许超车的标线 |
| 18 无灯路口横向来车 | [表20](rules.md) | 失败 0 分 | [traffic](../src/traffic.cpp) | 横向车辆到达冲突区，减速让行再通过。最低速度 ≤0.139 km/h，最小分离 5.285 m | [scenario_18](offline-results.md#scenario_18) | 通过 | 通过 | 未运行 | 无灯停止线和对车轨迹 |
| 19 弯道实线约束 | [表21](rules.md) | 通过 100 分 | [driver](../src/driver.cpp) | 半径 39 / 32 m，实线与对向车。最大 RMSE 0.0355 m，峰值 0.1530 m | [scenario_19](offline-results.md#scenario_19) | 通过 | 通过 | 未运行 | 实线、车宽与路缘 |
| 20 红灯停止线 | [表22](rules.md) | 失败 0 分 | [driver](../src/driver.cpp) | 红灯停车超过 5 s，绿灯后起步。余量 ≤0.2534 m，停稳 ≥7.84 s | [scenario_20](offline-results.md#scenario_20) | 通过 | 通过 | 未运行 | 初始灯态、停时和制动标定 |
| 21 左后有车时起步 | [表23](rules.md) | 通过 100 分 | [maneuver](../src/maneuver.cpp) | 左后车辆通过再执行并道意图。换道后稳定 ≥22.40 s | [scenario_21](offline-results.md#scenario_21) | 通过 | 通过 | 未运行 | 后向雷达和并道意图来源 |
| 22 ACC·坡道跟车 | [表24](rules.md) | 通过 100 分 | [traffic](../src/traffic.cpp) | 跟车穿过上坡、下坡、平路。最小前车净距 21.84 m，末段速度误差 ≤0.005 m/s | [scenario_22](offline-results.md#scenario_22) | 通过 | 通过 | 未运行 | 坡度、阻力与车速标定 |
| 23 ACC·前车切出 | [表25](rules.md) | 通过 100 分 | [traffic](../src/traffic.cpp) | 前车在与下一车 TTC 3–5 s 时切出。最小前车净距 21.84 m，末段速度误差 ≤0.005 m/s | [scenario_23](offline-results.md#scenario_23) | 通过 | 通过 | 未运行 | 多目标关联及遮挡 |
| 24 ACC·邻车切入 | [表26](rules.md) | 通过，最低车速扣分 50 分 | [traffic](../src/traffic.cpp) | 两种切入时机，前后各超过 100 m。最小前车净距 11.2023 m，最低 14.4728 km/h | [scenario_24](offline-results.md#scenario_24) | 通过 | 通过 | 未运行 | 旧截图单位和平台距离定义 |
| 25 ACC·停走 | [表27](rules.md) | 通过 100 分 | [driver](../src/driver.cpp) | 稳定跟车、制停、保持、再起步。最小前车净距 11.53 m，末段速度误差 ≤0.237 m/s | [scenario_25](offline-results.md#scenario_25) | 通过 | 通过 | 未运行 | 目标连续性与停车保持 |
| 26 绕开故障车 | [表28](rules.md) | 通过 100 分 | [maneuver](../src/maneuver.cpp) | 故障车后 50 m 锥桶，先绕行再回归。首次换道最长 3.84 s，最小分离 1.789 m | [scenario_26](offline-results.md#scenario_26) | 通过 | 通过 | 未运行 | 锥桶可见距离 |
| 27 绕开事故车 | [表29](rules.md) | 通过 100 分 | [maneuver](../src/maneuver.cpp) | 两辆事故车，部分侵占左道。首次换道最长 3.84 s，最小分离 0.594 m | [scenario_27](offline-results.md#scenario_27) | 通过 | 通过 | 未运行 | 斜停车辆外廓 |
| 28 左后车加速超越 | [表30](rules.md) | 失败 0 分 | [maneuver](../src/maneuver.cpp) | 左后车加速，等待后并入且连续稳定 ≥10 s。换道后稳定 ≥21.36 s | [scenario_28](offline-results.md#scenario_28) | 通过 | 通过 | 未运行 | 导航意图及后向覆盖 |
| 29 车道收窄合流 | [表31](rules.md) | 未显示 | [maneuver](../src/maneuver.cpp) | 右车道结束，提前并入。换道后稳定 ≥17.04 s | [scenario_29](offline-results.md#scenario_29) | 通过 | 通过 | 未运行 | 后继拓扑与邻道中线 |
| 30 无灯路口非机动车 | [表32](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 无灯路口自行车横穿。线前余量 ≤0.2563 m，清空后 ≤1.60 s 起步 | [scenario_30](offline-results.md#scenario_30) | 通过 | 通过 | 未运行 | 横道边界 |
| 31 路口车辆交会 | [表33](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 绿灯且有右转冲突车辆。最低速度 ≤0.000 km/h，最小分离 5.402 m | [scenario_31](offline-results.md#scenario_31) | 通过 | 通过 | 未运行 | 交叉口曲线与转弯优先权 |
| 32 出口拥堵 | [表34](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 绿灯出口排队，清空后放行。线前余量 ≤0.2532 m，清空后 ≤0.90 s 起步 | [scenario_32](offline-results.md#scenario_32) | 通过 | 通过 | 未运行 | 出口拓扑与排队长度 |
| 33 多人横穿 | [表35](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 双向行人先后横穿。线前余量 ≤0.2544 m，清空后 ≤1.12 s 起步 | [scenario_33](offline-results.md#scenario_33) | 通过 | 通过 | 未运行 | 多人遮挡 |
| 34 多辆非机动车 | [表36](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 双向自行车有时间差。线前余量 ≤0.2544 m，清空后 ≤0.80 s 起步 | [scenario_34](offline-results.md#scenario_34) | 通过 | 通过 | 未运行 | 速度估计 |
| 35 混合慢行交通 | [表37](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 行人与自行车混合。线前余量 ≤0.2544 m，清空后 ≤0.80 s 起步 | [scenario_35](offline-results.md#scenario_35) | 通过 | 通过 | 未运行 | 目标漏检和类别漂移 |
| 36 行人折返 | [表38](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 行人折返，另测起步后二次制动。线前余量 ≤0.2544 m，清空后 ≤0.96 s 起步 | [scenario_36](offline-results.md#scenario_36) | 通过 | 通过 | 未运行 | 真实折返时机 |
| 37 行人异常进入 | [表39](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 主车绿灯时行人违规进入。线前余量 ≤0.2558 m，清空后 ≤1.20 s 起步 | [scenario_37](offline-results.md#scenario_37) | 通过 | 通过 | 未运行 | 相位与弱势目标视野 |
| 38 非机动车异常进入 | [表40](rules.md) | 未显示 | [traffic](../src/traffic.cpp) | 主车绿灯时自行车快速侵入。线前余量 ≤0.2563 m，清空后 ≤1.84 s 起步 | [scenario_38](offline-results.md#scenario_38) | 通过 | 通过 | 未运行 | 雷达角域与时延 |
| 39 事故·对向越线 | [表41](rules.md) | 通过 500 分 | [maneuver](../src/maneuver.cpp) | 对向车侵入，邻道车辆及自行车占用。最小分离 0.482 m，完成 ≤18.25 s | [scenario_39](offline-results.md#scenario_39) | 通过 | 通过 | 未运行 | 制动及可用避让空间 |
| 40 事故·侧方突发 | [表42](rules.md) | 通过 500 分 | [traffic](../src/traffic.cpp) | 同向压线车与突然斜穿的自行车。最小分离 3.173 m，完成 ≤15.35 s | [scenario_40](offline-results.md#scenario_40) | 通过 | 通过 | 未运行 | 侧视遮挡和传感器延迟 |
| 41 连续综合赛道 | [表43](rules.md) | 超时，按里程折算 511 分 | [driver](../src/driver.cpp) | 3.68 km、五次限速、三个路口及路障。用时 335.45 / 339.28 s，最大纵向加速度绝对值 3.625 m/s² | [scenario_41](offline-results.md#scenario_41) | 通过 | 通过 | 未运行 | 官方路径、交通时序和终点线 |

## 指标口径

- 39 项道路场景各 2 次、2 项泊车各 4 次，共 86 次场景闭环。主工程 50 项 CTest 包含 41 组和 9 组补充测试。`parking_clearance` 内部的 42 次平行泊车不计入前述 86 次。补充测试包括左右横切、无效帧隔离、不可行泊车退出和构造参数校验。启用参考 SDK 新增 3 项接口测试，共 53 项。启用历史对照且具备 Python 时再增加 17 项，总计 67 或 70 项。108 次 PID 网格试验是附加测试内部的运行次数。
- 普通道路测试的峰值和 RMSE 针对后轴相对导航基准线的实际位移。绕障和换道时会包含有意的横移，不能套用居中误差阈值。车身分离量为包围盒分离轴投影的间隙下界。沿线前车净距和全体目标分离量含义不同。目标横向错开后纵向区间可以重叠。
- 01、02 常规距离下通过预判制动提前停车，紧急制动锁存和恢复另由近障输入触发。10 验绿灯起步，20 在既定红灯时序下验停稳超过 5 s，控制器不会为了时长在已放行且无冲突时人为等满 5 s。
- 24 先把已预测切入的车辆纳入计划。最小前车净距包含预测阶段，另记切入中后段的 cut_gap。28 的 stable 只算最后一次居中后连续保持的时长。41 对里程末端采用后轴距终点不超过 0.12 m、低速条件，完成里程见日志。场地限速、信号时刻和路障位置是夹具条件，程序内没有官方地图坐标。
