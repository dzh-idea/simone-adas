# 连接 NEVC-SimOne 并复测

## 证据和适用版本

本次使用 Windows x64、Visual Studio 2022 Community 17.12.3、MSVC 19.42.34435 和 CMake 3.29.5-msvc4 完成 Release、Debug 编译及链接。参考接口来自[同届公开项目的固定提交 7ea2611](https://github.com/D-Zed-529/simone-autodrive-competition/tree/7ea2611b3d93631da4833a556a0d848017a38175)。核对了 [SimOneIOStruct.h](https://github.com/D-Zed-529/simone-autodrive-competition/blob/7ea2611b3d93631da4833a556a0d848017a38175/include/Service/SimOneIOStruct.h)、Service、Sensor、PNC、HDMap、Evaluation 声明和同一提交的三个 x64 导入库。该头文件的 SHA-256 为 `b7d02f2d64843c28dafa6ca2ceac48f8a60a2ffd6e06397ee1fad7bea43d2d3d`。

以上资料只用于接口与链接检查。三个测试分别覆盖 SDK 结构体转换、帧循环和合成闭环驾驶。实际会话需要授权运行库、BridgeIO 与配套场景。连接后请记录实际 GetVersion() 和标定条件。历史兼容工具的独立边界见[回放说明](../legacy/lka/README.md)。

项目只包含自行编写的适配代码。参考仓库上层 MIT 许可不能覆盖有单独权利声明的 SDK。请从获授权的 NEVC 安装包取得配套开发文件和运行库。版本差异见[资料核对](references.md)。

## 在工程根目录构建

使用安装了“使用 C++ 的桌面开发”和 Windows SDK 的 VS 2022 x64 开发者 PowerShell。以下命令使用 CMake 3.21 或更高版本，以支持 VS 2022 生成器。开发包根目录应包含 `include`、`WinLibs`，也可以选择上一级包含 `SimOneAPI` 的目录。完整搜索规则见 [SimOne.cmake](../cmake/SimOne.cmake)。该适配器要求 `SimOneAPI.lib`、`HDMapModule.lib`（另识别 `HDMapModule2.0.lib` 的命名）和 `SSD.lib` 来自同一套 x64 开发包。后一个名称仅有查找支持，未验证它与旧版接口的兼容性。开启 SDK 时两种配置都使用 `/MD` 与 `_ITERATOR_DEBUG_LEVEL=0`，Debug 保留符号和 `/Od`。使用官方要求的 Microsoft VC++ x64 运行时。

```powershell
$kit = Read-Host 'NEVC SimOne SDK root'
cmake -S . -B build-simone -G "Visual Studio 17 2022" -A x64 -DADAS_WITH_SIMONE=ON -DBUILD_TESTING=ON "-DSIMONE_SDK_ROOT=$kit"
cmake --build build-simone --config Release --parallel
ctest --test-dir build-simone -C Release -R '^sdk_conversion$' -V
ctest --test-dir build-simone -C Release --output-on-failure
```

也可以在首次配置前给当前会话设置 `$env:SIMONE_SDK_ROOT = $kit`，省略命令行根目录参数。切换版本时使用新的构建目录或显式覆盖 CMake 缓存。未启用 `ADAS_WITH_SIMONE` 时仍能编译独立核心、`adas_offline` 和离线测试。

测试程序 [simone_conversion.cpp](../tests/simone_conversion.cpp) 以朝北行驶的主车、两侧车道点、恒速前车和安装角约 π 的后向雷达为输入。检查了相机 18 km/h 目标对 10 m/s 主车的相对纵向速度为 −5 m/s、后雷达 100 ms 延迟补偿、重叠检测去重和制动优先。它没有调用仿真服务。

## 连接控制器

1. 在组委会提供的主车和本地测试案例中确认主车 ID、BridgeIO IP、相机及雷达传感器 ID、采样率和观测覆盖范围。原赛季培训资料的四类主车为 NEVC_AEB、NEVC_LKA、NEVC_APA 和 NEVC_自动驾驶。确认本赛段的数据权限、地图和评测服务可用。默认主车 ID 为 `0`，SDK 默认桥接端口为 23789。
2. 从可信安装目录选取配套 DLL 所在文件夹，包括 `SimOneAPI.dll`、`HDMapModule.dll`、`SSD.dll` 及该版本的全部间接依赖。不要混用包，不要把来源不明的 DLL 复制到工程目录。启动器只对其创建的子进程设置 `SIMONE_RUNTIME_DIR`。直接运行 EXE 时须自行将该变量指向可信目录的绝对路径。实际设备名应与传感器管理界面一致。日志使用独立文件，防止覆盖前次记录。
3. 手动联调时由测试平台启动场景并等待控制器接入，在该会话运行以下命令。平台托管模式下只让平台启动一个控制器实例。示例要求 Python 3.9+。

```powershell
$runtime = Read-Host 'Authorized x64 SimOne runtime directory'
$exe = ".\build-simone\Release\simone_adas.exe"
& $exe --help
python .\scripts\run_simone.py --client $exe --runtime-dir "$runtime" --check
if ($LASTEXITCODE) { throw 'The required x64 files were not found or are invalid.' }
$log = Join-Path $env:TEMP ("simone-" + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + ".csv")
python .\scripts\run_simone.py --client $exe --runtime-dir "$runtime" --timeout 420 -- --config .\config\default.conf --host 127.0.0.1 --port 23789 --vehicle 0 --camera camera1 --radar radar1 --log "$log"
```

4. 托管时在本地端“资源库 → 控制器 → 更新控制系统”选择启动和结束脚本，测试后更新并刷新。启动脚本应进入工程根目录、设置进程级运行库路径，并使用上述实际设备参数启动一个实例。结束脚本只管理该实例，优先等待平台发出 Stop，让进程保存评测并正常退出。避免用进程名强杀所有控制器。脚本路径和凭据留在本机。
5. 进入“案例库 → 测试案例库”，先逐项运行训练案例。检查监控界面已切换到当前 API 控制器、控制帧持续前进，再核对评测页和本地 CSV。每次测试都用新进程，控制及滤波状态随用例重置。记录主车、SDK、标定、参数文件、场景变体和时间基准。整组回归前先完成下面的校准。

### 诊断与退出

- `--check` 只读本地适配器和三份所需 DLL 的 PE 头。它无法确认授权、依赖完整性、接口 ABI 或服务状态。仅在正式启动时加载本地适配器和指定目录中的配套库。加载失败返回 3，不会改跑离线程序。
- 配置时对 `InitSimOneAPIWithTimeOut` 做编译和链接探测。可用时传入 15,000 ms，参考包使用旧的 `InitSimOneAPI`。旧初始化和 `Wait` 均可能阻塞。示例中的 420 是总墙钟秒数，长路线需按仿真倍速和启动开销另设。启动器超时返回 124，手动中断返回 130，仅终止自己创建的客户端。这时不能推定评测已保存，请先在平台核对案例状态。
- `--port` 取 1 至 65535。控制器拒绝重复或倒退的运行帧、异常案例状态和覆盖既有遥测文件。当连续整场都没有可用帧、泊车未完成、控制下发失败或评测保存失败时返回非零。道路任务的程序退出码没有覆盖全部比赛判据。

### 参数与数据源

| 参数 | 含义及限制 |
| --- | --- |
| `--camera camera1 --radar radar1` | 默认调用目标级虚拟相机的 `GetSensorLaneInfo` 和 `GetSensorDetections`、毫米波雷达的 `GetRadarDetections`、主车 `GetGps` 中的 IMU、速度和轮速。没有 RGB 像素分割。 |
| `--radar front --radar rear` | 可重复传入不同雷达名。按安装位置、安装角和采样时刻转换，先对齐到本帧再去重。多雷达模式下日志的 radar_age_s 为对齐后的年龄。单前向传感器无法保证侧后覆盖。 |
| `--sensor sensorFusion1` | 使用仿真平台的目标级融合传感器，替代独立相机。未显式指定雷达时不再读独立雷达。是否能输出车道线取决于此传感器的配置及版本。 |
| `--truth` | 单独启用原比赛文件使用的 `GetGroundTruth` 通道，不能和相机、雷达或融合传感器参数组合。只在获准的本地对照实验中使用。该路径没有相机车道估计，不得计为相机闭环试验。默认路径不会自动切到真值。 |
| `--lane-frame world`、`--radar-frame sensor` | 各自可设为 `world`、`sensor`、`body`。分别指 OpenDRIVE 世界坐标、传感器坐标、后轴车体坐标。安装姿态使用 `GetSensorConfigurations` 的米和弧度值。相机目标固定取世界坐标。 |
| `--object-speed mps` | 相机、融合和真值条目的速度默认用 m/s。经实测确认是 km/h 后改为 `--object-speed kmh`。该参数不改变主车或雷达速度。 |
| `--radar-velocity relative` | 雷达速度按 m/s 处理。默认已减去主车平移速度。若通道给出绝对速度则指定 `absolute`。若为旋转坐标的时间导数，还需另行补偿杆臂和旋转项。 |
| `--merge left` 或 `--merge right` | 明确的一次性目标车道请求。标线、邻道方向、空间和未来占用仍须通过核心判定。适用于训练时外部导航给出车道意图的工况。 |
| `--parking` | 仅在明确的泊车任务中开启，与 `--merge` 互斥。需要地图车位四角和终点线上的末航点，末段方向应与出库通道一致。若仅有一个航点，用初始后轴至终点的方向。终点按后轴至前保险杠距离 `front` 与 `lineMargin` 换算为后轴停车点。 |

## 校准和失效处理

- 检查 [C++ 目标字段](https://simone-docs.51sim.com/en/SimOneCpp/struct_sim_one___data___sensor_detections___entry/index.html) 和 [Sensor API 概览](https://simone-docs.51sim.com/en/20_Developer_Manual/08_API_Function_Support/08_2_SensorAPI/index.html) 的速度单位差异。使用匀速靶车对照位置差分，在直道检查同速时闭合速度接近 0、静止障碍物的相对纵向速度接近负主车速度。核验雷达上报的航向和加速度是否与所选坐标一致，不能用径向速度替代完整速度矢量。
- 通过[安装姿态](https://simone-docs.51sim.com/en/SimOneCpp/struct_sim_one___data___sensor_configuration/index.html)及已知边界检查车体系 X 向前、Y 向左。[车道线数组](https://simone-docs.51sim.com/SimOneCpp/struct_sim_one___data___lane_line_info/index.html)没有独立有效点数，适配器按实际容量遍历，剔除零填充、非有限值、范围外及连续重复点。首次直道居中回放时检查左右边界的 Y 坐标符号、点数、`camera_lane`、`control_error_m` 和 `control_heading_rad`。地图回退时不能把地图跟踪结果解释为相机测量精度。
- 主车 GPS 采用后轴位置和航向，速度投影至车身纵轴。后轮平均速度与投影速度绝对值之差小于 0.5 m/s 且满足速度门限时，后轮速度取 25% 权重。偏航角速度来自 [IMU](https://simone-docs.51sim.com/SimOneCpp/struct_sim_one___data___i_m_u/index.html) 的 `angVelZ`，单位 rad/s。参考包的时间戳单位为毫秒。首次联调核对它随仿真推进，暂停、倍速及恢复时均应与引擎时钟一致。
- 本帧各观测时间差必须在 0 至 150 ms。相机或任一指定雷达不可用时，不发起新换道。普通驾驶可保留有效目标源，泊车模式将两路检测状态都设为失效并制动。无效 GPS、无可用目标源和无可用路线都要检查制动保护。示例代码中的安装位置、前后视野和近距离盲区均须按实际车模验证。没有检测到障碍不能证明传感器视野完整。
- 检查百分比转向的负值是否左转。核心以向左为正的前轮角弧度表示转向，适配器输出 `clamp(-steer / maxSteer, -1, 1)`。该线性映射需按车辆模型实测，方向盘角度、车轮角和百分比不能直接互换。油门和制动用百分比模式，范围 0 至 1，制动时油门清零。D、R 使用 SDK 枚举。用低速直行、定圆、静止换挡和制动实验核对轴距、前后车身距离、`maxSteer`、转角变化率、加速和制动力。

## 地图、同步与判定边界

[地图适配](../src/simone_map.cpp) 每秒检查航点变化，换道执行期间暂缓替换。单航点取车道中心线并按初始航向定向。多航点检查生成结果与所有必经点索引，成功后才替换旧路线。刷新失败后在恢复前不沿用旧路线发送正常行驶命令。泊车任务中途被替换会触发保护，应重新初始化该案例。泊车使用地图车位四角，车位中停放的车辆由观测提供。适配器没有将全部路缘自动转为碰撞矩形，泊车前需验证传感器确实覆盖路侧边界和两侧邻车。

地图前视 110 m，沿路线约每 4 m 查询一次车道。相邻机动车道必须同向、位置正确且标线允许，摄像头实线可否决换道。无后继车道时结合路段末端与剩余路线判断收窄。限速按地图标志类型、有效车道、朝向、值和单位过滤。信号按车道、停止线、后继方向和主车关联筛选，冲突灯态按未知处理。短连接段、分层道路、同车道多个转向灯和缺少标志绑定的地图仍需重点实测。日志 `light` 的 0 至 4 依次表示无灯、红、黄、绿和未知。停止线距离从后轴量起，检查车头余量时还需减去 `front`。

[主循环](../src/simone.cpp) 初始化评测，地图加载超时为 20 s。每个运行帧一次 `SetDrive`，灯光单独发送。运行帧和暂停帧通过作用域对象调用 `NextFrame`，Stop 后保存评测并终止连接。该版 SDK 的 `Wait()` 没有超时参数，桥接端中断须通过平台检查会话。退出码 1 表示初始化或参数等异常，2 表示输出、保存、日志、终止失败或全程没有有效运行帧。正常结束也不能代替平台评分。

复测按[逐项验收矩阵](scenario-matrix.md)对照规则。先查限速过牌、交叉通行让行、红灯线前余量与停时、切入最小车距与车速、侧后加速车和换道后的稳定时段，再查连续路线中每次停滞的原因。LKA 以独立道路基准逐帧统计 `lateral_m` 的均方根和绝对峰值，另报相机有效率、时间窗、初始扰动和采样周期。换道与泊车不并入持续居中统计。碰撞、压线和最终得分都须保留平台记录。

## 主循环与测试隔离

正式入口 [simone_main.cpp](../src/simone_main.cpp) 通过 `simone_nevc.dll` 导出的 `RunSimOneSession` 调用 `runSession`，真实地图载入和查询只在 [simone_map.cpp](../src/simone_map.cpp) 实现。`sdk_session` 单独链接同一主循环，使用合成服务响应和直线地图。参考头文件声明用于检查函数签名，测试程序不链接 SDK 导入库。[sdk_closed_loop](../tests/simone_driving.cpp) 使用合成目标级传感器、GPS 和地图，将输出结构体中的控制量解码为运动学输入，检查四项闭环、时间戳、同步和清理。两个测试均无网络请求，不得用于上平台。

车道线采样时间独立于目标检测，重复曝光不再修正滤波器。`--truth` 在规定时限内用世界系速度和加速度将目标推进到主车观测时刻。灯光写失败后该帧的控制请求改为制动，保留挡位和转角并报告失败。若控制接口本身返回失败，程序无法证明制动已生效。结束时分别检查评测保存与平台终止。
