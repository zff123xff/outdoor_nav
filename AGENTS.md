# 当前开发分支架构约束（室内外连续导航）
以下优先于此文件旧模式描述：新分支仅用常驻导航 FAST-LIO + NDT 内部校正 + PX4 EKF2 融合的导航组合。公共导航 TF 为静态单位 map→odom、融合位姿转换后的 odom→base_link；NDT 校正不能广播公共 TF。建图实例和后台通过 mapping/ 隔离，使用独立内部坐标及私有动态 TF。几何退化：前端测量子空间降权，后端保持严重退化拒绝，跟踪弱方向降低校正量；弱几何禁止增量地图写入。部署仅使用一个 install overlay；真机参数写入、运动须经验证后启用。以 README 与当前源码为准，旧 GPS-only、AMCL、动态导航 map→odom 路径的描述不再作为当前目标架构。

## 1. 项目开发原则

本项目为多机器人自主导航系统，涉及真实机器人、仿真、激光惯性里程计、点云建图、地图匹配定位、GPS 导航、路径规划、局部避障和机器人控制。

开发过程中必须遵守以下原则：

- 优先保证系统正确性、稳定性、实时性和可维护性。
- 优先采用简单、明确、统一的系统架构。
- 优先复用现有模块、算法和接口，不重复实现已有功能。
- 禁止为了修复局部问题不断叠加补偿逻辑。
- 禁止未经要求进行大规模重构。
- 禁止擅自修改与当前任务无关的算法、参数和配置。
- 禁止通过掩盖异常、降低判断标准或删除测试使测试通过。
- 发现问题时应首先定位根因，而不是直接增加滤波器、补偿项或容错分支。
- 不确定现有代码行为时，先阅读实际源码和启动配置，不得根据变量名称或通用算法原理猜测。

## 2. 唯一 TF 架构

整个项目必须遵守统一 TF 主干：

```text
<namespace>/map
└── <namespace>/odom
    └── <namespace>/base_link
        └── <namespace>/livox_frame
            └── <namespace>/imu_link
```

允许真实物理传感器作为静态分支接入主树。

主干只允许两条独立估计的动态坐标关系：

- `odom → base_link`：连续运动估计。
- `map → odom`：全局定位或地图优化修正。

其他坐标关系必须通过统一 TF 树推导。

严格禁止：

- 新增重复的世界坐标系。
- 新增额外的姿态校正坐标系。
- 独立维护与主 TF 树不一致的机器人位姿。
- 同一条 TF 存在多个发布者。
- 同一个 child frame 存在多个父节点。
- 将 ROS namespace 误认为会自动修改 TF frame_id。
- 通过修改 frame_id 伪装数据坐标变换。
- 在不同模块中重复实现相同的坐标变换逻辑。

算法内部必要的状态变量、历史关键帧位姿和数学运算不受上述对外 TF 数量限制。

## 3. 坐标系语义

统一采用右手坐标系。

### map

- 全局地图参考坐标系。
- Z 轴与重力方向相反。
- 用于全局地图、全局定位、全局规划和全局代价地图。
- 新建地图的目标原点定义为机器人初始 base_link 原点。
- X 轴为机器人初始前进方向在水平面上的投影。
- 历史地图必须保持其原有坐标定义，不允许静默修改。

### odom

- 连续局部里程计坐标系。
- FAST-LIO 冷启动原点为初始 base_link 原点，Z 与重力相反，X 为初始本体前向水平投影。估计对象仍为 IMU，完整安装外参由唯一配置复合得到。
- 仅在首个有效状态和局部地图建立前初始化基准；恢复、重定位、回环不得重置 odom。注册点云与里程计共享同一 odom。
- 不因回环、重定位或全局匹配修正发生跳变。
- 用于局部地图、局部代价地图和连续运动估计。

### base_link

- 机器人本体参考坐标系。
- 原点定义为机器狗自然站立时四足端平面的中心。
- X 朝前，Y 朝左，Z 朝上。
- 保留机器人真实三维姿态。
- 禁止强制清零 roll、pitch 或 z。

### livox_frame

- MID360 原始激光雷达坐标系。
- 保留实际安装位置及安装倾角。

### imu_link

- MID360 内置 IMU 坐标系。
- 保留真实物理坐标定义。

## 4. 外参管理

全项目只能存在一个权威传感器外参配置来源。

包括：

- base_link 到 livox_frame 的完整旋转和平移。
- livox_frame 到 imu_link 的完整旋转和平移。
- 其他实际传感器的安装外参。

要求：

- 外参统一使用完整 SE(3) 刚体变换。
- 明确矩阵方向、旋转约定、平移含义和角度单位。
- FAST-LIO 内部外参与静态 TF 必须来源一致。
- 固定安装的 LiDAR-IMU 外参默认禁止在线估计。
- 不允许在多个 YAML、C++ 或 Python 模块中分别维护同一外参。
- 不允许硬编码雷达安装倾角。
- 不允许直接通过欧拉角加减进行姿态补偿。
- 不允许对已经重力对齐的点云再次进行安装倾角补偿。

修改物理传感器安装位置或倾角时，原则上只需要修改统一外参配置。

## 5. FAST-LIO 约束

FAST-LIO 负责：

- IMU 状态传播。
- 点云运动去畸变。
- 局部点云匹配。
- 迭代卡尔曼滤波状态更新。
- 连续激光惯性里程计估计。

FAST-LIO 内部使用原生 IMU 和 LiDAR 坐标定义。

对外输出：

- odom 系下的 IMU 位姿。
- 去畸变后的 imu_link 系点云。
- odom 系注册点云。

FAST-LIO 不允许独立广播与主 TF 树冲突的动态 TF。

未经明确要求，不修改：

- 状态向量定义。
- SO(3) 扰动约定。
- IMU 状态传播模型。
- 重力初始化算法。
- 点云去畸变核心算法。
- 迭代卡尔曼滤波更新机制。
- 局部地图匹配核心算法。

发现核心算法问题时，应先给出数学依据、源码证据和实验结果。

## 6. 连续里程计

由 nav2_input_bridge 统一负责对外发布 odom → base_link。

FAST-LIO 模式：

```text
T_odom_base = T_odom_imu × inverse(T_base_imu)
```

GPS 模式使用明确选定的连续里程计来源，不依赖 FAST-LIO，也不应用 MID360 安装外参。

不同里程计来源必须明确互斥，禁止多个来源同时更新同一连续位姿。

Odometry 的 pose、twist、covariance、frame_id、child_frame_id 和时间戳必须保持数学一致。

传感器位姿转换为本体位姿时必须考虑完整旋转、平移和杆臂效应。

## 7. 点云匹配定位

已有 PCD 地图定位默认采用：

```text
FAST-LIO 连续里程计 + NDT 全局地图匹配
```

约束：

- 匹配源优先使用 FAST-LIO 去畸变后的 IMU 系点云。
- 目标 PCD 处于 map 坐标系。
- 匹配初值由统一 TF 关系推导。
- 明确匹配结果是绝对变换还是相对初值的增量。
- 禁止重复叠加匹配初值。
- 匹配结果只用于更新 map → odom。
- 不允许匹配结果直接覆盖连续里程计。

对于 IMU 系点云匹配：

```text
T_map_imu_init = T_map_odom × T_odom_imu

T_map_odom = T_map_imu_match × inverse(T_odom_imu)
```

保留匹配收敛、fitness、修正幅度及失败拒绝机制。

匹配失败时应保留上一有效全局校正关系，而不是发布未经验证的匹配结果。

initialpose、目标位置和导航控制均采用 base_link 语义。

## 8. 建图与后端优化

当前建图架构采用：

- FAST-LIO 实时连续估计。
- 关键帧采集。
- NDT 回环配准。
- Ceres 位姿图优化。
- 静态体素筛选。
- 全局地图重建。

当前后端回环及位姿图优化由地图优化保存服务触发，不得擅自改为在线高频优化。

后端允许维护：

- 原始 odom 系关键帧位姿。
- 优化后的 map 系关键帧位姿。
- 去畸变关键帧点云。
- 里程计约束。
- 回环约束。
- 地图匹配先验。

新建地图的全局地图必须根据优化后的历史关键帧位姿重建。已有 PCD 的增量建图维持原 map 坐标基准，实时分块更新，不累计历史关键帧、不进行位姿图优化；直接保存 WorkingMap。

禁止使用当前 map → odom 无条件修正所有历史关键帧。

全局优化不得破坏 odom → base_link 的连续性。

优先支持关键帧数据持久化和离线地图重建，减少重复实机采集的成本。

## 9. 点云去畸变

建图和全局点云匹配必须使用经过正确运动去畸变的点云。

要求：

- 保留并核对逐点采样时间。
- 明确逐点时间单位。
- 检查 LiDAR 与 IMU 时间同步。
- 明确点云扫描起止时刻及参考时刻。
- 确保 IMU 数据覆盖点云扫描时间。
- 点云与对应位姿时间戳必须一致。
- 禁止重复去畸变。
- 禁止用单次 TF 坐标转换代替运动去畸变。

射线投射需要区分真实激光发射原点与扫描结束时刻的近似原点。

对降采样点进行射线投射时，应评估体素质心是否能够代表真实回波。

GPS 模式没有 FAST-LIO 时，必须明确原始障碍物点云的去畸变能力边界。

## 10. 地图与动态物体处理

区分以下地图：

- FAST-LIO 内部局部匹配地图。
- 全局静态 PCD 地图。
- 建图过程中的实时预览栅格。
- 最终静态导航栅格。
- 局部滚动障碍物地图。
- 局部代价地图。

全局静态地图追求长期稳定。

局部避障地图追求实时真实性。

新建地图动态物体清理复用 build_static_map；增量建图复用 DDA 射线遍历和同帧命中否决策略，采用有界实时证据，不重放历史关键帧。

禁止：

- 因为全局地图需要去除动态物体，就过滤掉实时避障中的真实障碍物。
- 将未观测区域直接判定为已有障碍的清除证据。导航策略可允许未知区域通行，但不得据此清空历史占据。
- 因为旧地图中的障碍物没有被重新观测到，就直接删除它。
- 将点云降采样或运动去畸变等同于动态物体清除。

动态体素筛选应考虑观测次数、遮挡、视角独立性和误删风险。

## 11. PCD 与 OccupancyGrid 一致性

PCD 和二维导航地图必须共享一致的 map 坐标基准及障碍物几何。

实时 OccupancyGrid 可以作为建图预览。

最终优化地图保存的目标流程为：

1. 回环检测。
2. 位姿图优化。
3. 历史关键帧重投影。
4. 静态点云重建。
5. 基于优化位姿重建最终二维导航地图。
6. 保存对应版本的 PCD 和栅格地图。

不得将未经历史位姿重投影的实时栅格直接宣称为全局优化地图。

二维栅格必须正确区分：

- 占据。
- 自由。
- 未知。

地图保存、加载和显示过程中禁止隐式旋转、平移、缩放或倾角补偿。

历史地图需要迁移时，必须提供明确的坐标变换和版本说明。

PCD 地图的几何坐标定义不得与某个机器人 namespace 强绑定。

## 12. 时间戳与异步消息处理

所有涉及空间坐标变换的操作必须明确数据采样时间。

禁止使用最新动态 TF 无条件替代历史消息对应时刻的 TF。

要求：

- 使用消息实际 frame_id 和采样时间进行 TF 查询。
- 区分 ROS 时间、传感器时间、系统时间和单调时钟。
- TF 晚到时采用有界等待队列或消息过滤机制。
- 禁止在单线程高频回调中阻塞等待其他回调才能提供的数据。
- 禁止伪造时间戳掩盖同步错误。
- 明确缓存容量、等待超时、乱序处理及丢帧策略。
- 检查跨设备时钟同步。
- 保持点云、里程计、TF 和地图更新的时间语义一致。

## 13. 导航规划与控制

统一坐标约定：

| 模块 | 坐标系 |
|---|---|
| 全局地图 | map |
| 全局路径 | map |
| 全局代价地图 | map |
| 局部滚动地图 | odom |
| 局部代价地图 | odom |
| 机器人碰撞轮廓 | base_link |
| 控制器本体计算 | base_link |
| 速度控制指令 | 机器人本体坐标系 |

二维规划应通过明确的二维投影实现，不允许修改真实三维 TF 姿态。

未经明确要求，不修改全局规划器、TEB 控制器、避障策略及运动控制参数。

修改控制器时必须考虑机器人实际运动能力、碰撞风险及失效后的安全行为。

## 14. map_editor

map_editor 负责地图显示、地图编辑、初始位姿输入和导航交互，不负责重新定义定位坐标系。

要求：

- 地图显示和实际导航使用相同的 map 坐标定义。
- PCD 和 OccupancyGrid 显示不得存在额外地图补偿。
- 新地图数据应明确替换旧版本，避免图层意外叠加。
- 导航目标与 initialpose 必须使用不同接口和明确的交互模式。
- 目标点应通过项目已有导航任务接口发送。
- 支持在 PCD 地图中直接选取导航目标。
- 多机器人目标发送必须使用当前选中机器人的 namespace。
- 地图未加载、定位无效或导航服务不可用时不得误启动导航。
- 渲染坐标与 ROS 坐标之间的转换必须集中管理。

## 15. 多机器人与运行模式

必须保持多机器人 namespace 隔离。

包括：

- Topic。
- Service。
- Action。
- TF frame。
- 地图发布。
- 导航任务。
- 机器人控制指令。

禁止硬编码 robot_1 或其他具体机器人编号作为通用实现。

建图、PCD 定位、AMCL 定位、GPS 导航、仿真及真实机器人运行模式必须具有明确的启动边界。

每种运行模式必须明确：

- 连续里程计来源。
- 全局定位来源。
- TF 发布权。
- 点云来源。
- 地图来源。
- 必要依赖。

禁止一个运行模式无故依赖另一个运行模式的节点或话题。

## 16. 性能与资源管理

项目需要运行在 Jetson 等资源有限的边缘计算设备上。

要求：

- 高频回调中避免不必要的点云复制和重复坐标转换。
- 避免无界缓存和无界消息队列。
- 避免高频同步磁盘写入。
- 避免大量无节制的终端日志。
- 避免阻塞实时控制及传感器数据处理。
- 重型地图优化及清理优先放在非实时处理阶段。
- 不盲目提高线程数、队列大小或更新频率。
- 性能优化必须基于实际耗时、CPU、内存、带宽及丢帧数据。

## 17. 诊断与故障排查

发现异常时，优先增加必要的可观测性。

可以使用：

- rosbag2。
- 结构化 CSV 或 JSONL 日志。
- ROS diagnostics。
- 模块处理耗时统计。
- 时间戳及 TF 查询统计。
- 点云残差分析。
- 地图和位姿可视化。

诊断功能默认关闭，并允许按模块启用。

禁止为了增加诊断而明显改变生产系统的时序。

排查问题时应建立完整证据链：

```text
原始数据
→ 数据预处理
→ 状态估计
→ 坐标转换
→ 地图更新
→ 规划控制
→ 最终显示或执行结果
```

优先找到异常首次出现的环节。

不得将相关性直接认定为根因。

## 18. 代码修改规范

修改前：

- 阅读相关源码、配置、launch 和测试。
- 确认实际运行路径。
- 明确问题根因或待验证假设。
- 确定最小修改范围。

修改时：

- 保持现有代码风格。
- 优先删除重复逻辑，而不是增加新的适配层。
- 不新增无意义的包装函数或抽象。
- 不重复实现已有工具函数。
- 参数具有明确含义、单位和合理默认值。
- 对异常情况提供明确、可诊断的处理方式。
- 重要数学运算注明输入输出坐标系和变换方向。

修改后：

- 检查相关调用方和启动配置。
- 删除确认不再使用的遗留逻辑。
- 更新相关测试和必要文档。
- 检查 git diff，避免无关修改。

不得覆盖用户尚未提交的修改，不得擅自执行破坏性 Git 操作。

## 19. 测试与验收

区分以下验证等级：

1. 源码审计。
2. 编译验证。
3. 单元测试。
4. 合成数据测试。
5. ROS 运行时集成测试。
6. 真实硬件测试。

禁止将较低等级验证宣称为较高等级验证。

编译成功不代表算法正确。

合成数据测试通过不代表真实传感器和实际运动验证通过。

涉及坐标变换的测试应覆盖：

- 非零旋转。
- 非零平移。
- 非零杆臂。
- 非零安装倾角。
- 不同时间戳。
- 不同机器人 namespace。
- 不同设备外参。
- 动态运动状态。

修改后必须明确报告已运行的测试、测试结果、未运行的测试和剩余风险。

## 20. Agent 工作方式

当用户要求审计时，只进行审计，不修改生产代码。

当用户要求方案设计时，先提供架构、数学依据、影响范围和实施方案。

当用户明确要求实施时，在约定范围内完成修改及验证。

对于重要架构调整，必须先明确方案及影响，不得擅自改变项目长期设计原则。

对于局部明确的缺陷，可以直接进行最小范围修复。

遇到需求与本文件架构约束冲突时，应明确指出冲突及影响。

任务完成后，报告：

- 实际完成的工作。
- 修改文件及关键位置。
- 修改原因。
- 修改前后的行为差异。
- 测试及验证结果。
- 尚未确认的问题。

禁止编造源码内容、运行结果、测试结果或硬件验证结果。

始终优先保证工程正确性，而不是单纯追求任务完成数量。

## ROS 2 Overlay 与 ABI 一致性规范

### 1. 禁止不兼容的二进制与动态库混用

- 工作区存在修改过的 ROS 2 功能包时，不得默认认为 `/opt/ros/humble` 中的预编译二进制、动态库及插件与工作区版本 ABI 兼容。
- 如果修改涉及公共头文件、类成员、继承关系、虚函数、公共接口或数据结构，必须检查并重新编译所有受 ABI 变化影响的直接和间接依赖包。
- 对于 Nav2 等大量使用 pluginlib 动态加载机制的框架，必须同时检查主程序、核心库和运行时插件的版本及 ABI 一致性。
- 新增上游源码包时，优先使用与当前工作区 fork 一致的版本或 Git commit，不得擅自升级到最新版。
- 不得通过修改 `LD_LIBRARY_PATH` 强行掩盖 ABI 不兼容问题。

### 2. 编译规范

- 编译前确认 underlay、overlay 的加载顺序及依赖来源。
- 使用 CMakeCache.txt 和 compile_commands.json 检查实际使用的头文件和依赖库路径。
- 默认使用 `-DCMAKE_BUILD_TYPE=Release`，避免未优化构建导致严重的运行性能下降。
- 不得为了消除编译错误而擅自修改已有 fork 的公共接口。
- 优先进行最小范围的必要重编译；如果涉及 ABI 变化，必须覆盖所有受影响的下游依赖。

### 3. 运行时验证

不得仅凭编译成功或 `ros2 pkg prefix` 的输出判定修复成功。必要时使用以下手段验证：

- `ldd`：检查动态链接依赖。
- `/proc/<PID>/exe`：确认实际运行的二进制来源。
- `/proc/<PID>/maps`：确认实际加载的动态库和运行时插件来源。
- ROS 2 lifecycle：确认生命周期节点能够正常进入 active 状态。
- 功能测试及多次重启测试：确认功能正常且不存在间歇性崩溃。

### 4. 异常崩溃排查

当出现 SIGSEGV、SIGABRT、double free、堆损坏或 DDS 内部断言失败时：

- 不得仅根据崩溃调用栈认定 DDS 是根因。
- 应优先检查近期修改、内存越界、ABI 不兼容以及系统包与工作区编译产物混用。
- 区分已确认事实、疑似根因和经过实验验证的结论。
- 修复前后应尽可能进行控制变量的对照实验。

### 5. 已知历史问题

本项目曾出现系统 Nav2 1.1.20 的 planner_server 加载工作区 Nav2 1.1.18 fork 的动态库，导致疑似 ABI 不兼容及间歇性崩溃。

后续新增 Nav2 功能包或插件时，必须主动检查其编译时依赖与运行时加载库是否一致，避免重现此类问题。

## 代码实现效率与验证原则

### 1. 实现优先

当任务已经明确指定目标函数、功能要求和实现流程时，应优先完成实际代码修改，而不是反复进行大范围源码审计或方案论证。

阅读源码的范围应以当前任务涉及的函数、直接调用关系、必要的数据结构和共享状态为主。

不得因为尚未开始的后续模块存在潜在风险而停止当前独立功能的实现。

### 2. 避免重复检查

- 已经阅读且没有发生修改的源码，不需要反复读取。
- 已经确认的调用关系和数据结构，不需要重复验证。
- 已经通过且不受本次修改影响的测试，不需要反复执行。
- 除非发现新的异常证据，否则不重新调查已经确认的问题。
- 不在每个小函数实现完成后重新审计整个工程。

### 3. 分阶段实现与验证

对于包含多个函数的任务：

1. 阅读必要源码并确定接口。
2. 完成当前阶段要求的所有函数。
3. 接入实际调用链。
4. 统一进行编译。
5. 执行与本次修改直接相关的测试。
6. 根据具体失败结果进行修复。
7. 完成后进行一次必要的代码审查。

如果多个函数属于同一模块，应优先批量完成实现，再统一编译和测试。

### 4. 控制测试范围

优先运行本次修改涉及的单元测试和必要的回归测试。

完整系统测试、全量回归测试及硬件集成测试应在对应阶段完成后集中进行。

禁止在代码尚未完成时反复执行与当前修改无关的测试。

但涉及状态一致性、时间轴、并发访问及地图安全的关键测试不得省略。

### 5. 不得提前结束任务

如果当前任务包含多个独立功能，不得仅实现其中风险最低的一项后结束任务。

遇到技术阻塞时：

- 明确具体阻塞位置。
- 尝试解决该阻塞。
- 继续实现不依赖该阻塞的其他功能。
- 仅将真正无法完成的部分标记为未完成。

### 6. 简化最终交付

最终报告只需要提供：

- 修改文件及关键函数位置；
- 实际完成的功能；
- 尚未完成的功能；
- 编译及相关测试结果；
- 必要的技术限制。

除非用户明确要求，否则无需在最终回复中重复输出完整源码、全部测试日志或已经确认的调用关系。

不得将未经验证的功能标记为已完成。

### 7. 禁止形式主义

源码审计、测试、文档和进度记录均服务于实际功能实现。

不得以反复审计、重复测试、增加文档、建立空接口或不断完善实施计划代替实际代码开发。

## LIO Backend 点云处理与地图分辨率约束

1. 禁止使用单一体素分辨率参数同时控制实时配准、关键帧存储、增量地图、回环检测、静态证据和最终地图输出。
2. 各点云处理模块必须具有明确的输入点云来源、坐标系、空间分辨率和生命周期。
3. 实时配准点云的降采样不得降低关键帧存储点云及最终优化地图的几何精度。
4. 关键帧原始存储点云是回环优化后重建全局地图的几何来源，不得被实时配准或回环检测使用的粗粒度点云覆盖。
5. 点云降采样不可逆。禁止通过对粗粒度点云执行更细粒度降采样的方式宣称恢复点云细节。
6. NDT 源点云降采样、目标点云降采样与 NDT 内部分布网格必须保持独立语义。
7. 静态证据网格负责静态与动态判定，最终输出网格负责地图几何表达，两者不得重新耦合。
8. 射线追踪必须使用与证据网格一致的坐标系和体素索引。射线输入采样密度可独立配置，但修改采样方式时必须验证自由空间证据的统计语义。
9. 最终优化 PCD 必须来源于优化后关键帧位姿所对应的几何点云，经静态证据筛选后，再使用独立的输出体素分辨率生成。
10. 地图重建过程中应避免无必要的大型点云复制、重复降采样、重复目标地图构建和无界内存增长。
11. 在线定位应优先保证实时性。回环检测、全局地图重建及 PCD 保存不得无控制地阻塞实时定位和传感器数据接收。
12. 所有点云性能优化必须基于可测量的分阶段耗时、点数及资源使用情况，不得仅凭经验修改全局分辨率。
13. 新增或修改点云处理环节时，必须同步检查上下游数据来源、实际分辨率、坐标系语义和最终地图输出影响。
14. 不允许通过点云处理性能优化引入额外的隐式坐标变换，不允许破坏既有 TF 主树及 map、odom、base_link、IMU 和 LiDAR 的坐标约定。
15. 修改默认参数或证据统计机制时，必须进行兼容性及地图质量验证。
16. 不得通过放宽 FAST-LIO IMU 时间断层保护阈值来掩盖 backend 计算负载问题。

## NDT 重定位实施约束

- NDT 的数值停止状态不等于定位成功。不得只依据 hasConverged 接受结果。
- 平移、旋转收敛参数必须按实际 PCL 版本语义换算并注明单位。PCL 1.12.1 的平移 epsilon 比较平移增量平方，旋转 epsilon 使用旋转余弦。
- 重定位按直接匹配、本地搜索、完整搜索逐级扩大范围。候选初值不得重复求解，已评价的候选应复用结果。
- candidate map→odom 与 committed map→odom 必须隔离。未通过完整匹配质量和位姿检查的候选不得进入正式导航 TF。
- 重定位请求必须有 request ID、有限等待和计算预算、取消及唯一终态。正式提交前必须检查请求和地图 generation。
- 重定位只能修正 map→odom，不得破坏 odom→base_link 连续性。常规跟踪和重定位必须有明确的校正写入权限。
- 不得无依据增加点云降采样或坐标变换环节。导航就绪状态独立于 NDT 收敛和后端提交状态。
- 参数和质量阈值未经真实数据及硬件标定时属于工程初值。合成数据与编译结果不能证明 NX 性能或真实机器人安全验收。
- PCD 重定位的点云/里程计、外参、地图指针、先验、配置和 generation 必须组成一致快照；NDT、目标体素及近邻结构只由匹配 worker 操作，禁止在 ROS 回调或保存服务中直接执行 `align()`。
- NDT 计算期间不得持有 `state_mutex` 或请求管理锁。请求超时和取消由独立请求状态管理及时标记；标准 PCL `align()` 不可强杀，迟到结果必须在提交时再次校验请求及地图 generation 并丢弃。
- 正式 `map→odom` 提交必须在同一同步保护范围内验证请求、地图、截止时间和校正写入权限。候选计算不得发布 TF 或 localized 状态。

## 定位实时性优化约束

- 在线定位的过期配对在入队前和点云转换前拒绝；保留原有正式使用与提交时的时效性、generation 和质量检查，不放宽时间阈值。
- 目标地图空间索引只由匹配 worker 持有，在地图 identity 或 generation 变化时重建。裁剪成员、输入顺序、NDT 目标范围和匹配质量语义保持不变，无法使用索引时回退原 CropBox。
- FAST-LIO 的过载处理必须保留连续 IMU 状态与协方差传播、扫描去畸变所需轨迹及既有事务恢复机制，不得简单丢弃 IMU 或伪造时间戳。
- 全局修正广播与控制器时效性解耦仍需单独实现及验证，不允许仅通过刷新旧 TF 时间戳绕过停车保护。
- 本次仅完成后端过期输入拒绝及精确裁剪索引；独立 C++ 合成索引测试通过，ROS/PCL 集成编译和 NX 实机验证未执行，不宣称已修复前端积压。

### FAST-LIO 积压追赶第一阶段

- 本轮及后续定位实时性修改统一使用既有分支 `fix/localization-realtime`，不直接修改 slam。
- FAST-LIO 和 lio_backend 均为主仓库直接跟踪的普通源码包，分别位于 `src/slam/FAST_LIO` 与 `src/slam/lio_backend`；`src/slam/slam_debug_recorder` 保持不变。禁止恢复重复源码目录、嵌套 Git 指针或重复应用已合入的积压补丁。
- MID360 在有效激光后验与当前传播终点一致时，允许从已获得 IMU 右侧覆盖的积压扫描中选择较新帧。触发条件为已覆盖扫描时间跨度至少 200 ms，单次跳帧追赶传播跨度上限 350 ms，均为待实机验证工程初值；不改变 IMU 硬断层阈值。
- 三个激光队列同步移除被跳过的观测，保留所有未提交 IMU 样本，由既有事务传播、去畸变、状态与协方差校验及恢复机制决定是否提交。跳帧时使动态清理证据失效。禁止修改历史数据时间戳或安全检查。
- runtime_pos_log_enable=false 时停止逐帧 pre-update 文件写入。
- 已在用户上传的 FAST-LIO.zip 原始源码上通过补丁应用检查，并独立编译运行 C++17 lidar_backlog 测试。未完成 ROS/PCL 整体编译、真实 IMU 传播回归和 NX 验证；尚未改线程组织或实现硬队列上限。

### SLAM 源码目录约束

- SLAM 相关 ROS 包统一位于 `src/slam/`，保持 ROS package 名、接口、参数及 TF 语义不变。迁移时同步更新测试、诊断脚本和文档的源路径；旧路径的构建缓存需要重新配置。ikd-Tree 源码随 FAST-LIO 一起直接管理。

### Localization TF publication decoupling

- In PCD localization mode, only accepted NDT results update the committed map→odom relation. Match observation stamp, commit ROS time and effective TF publication stamp are independent. Never compare a delayed match against the latest effective TF stamp when deciding whether it may commit.
- Publish the committed piecewise-constant relation from validated real odometry sample timestamps, monotonically, without waiting for NDT. No publication while relocation is active/blocked, no map or committed correction exists, or odometry/correction observation is stale. Do not use now() as an effective TF stamp. Keep the adapter the sole map TF broadcaster; mapping mode is unchanged.
- Initial publication limits: odom age 0.30 s, accepted correction observation age 2.0 s; these are engineering limits requiring NX drift and latency validation. Failed matches do not extend correction validity. Controller freshness and timeout parameters stay unchanged. A stale committed relocation may require a fresh successful tracking update before TF resumes.


## Binary costmaps and goal validation

- Go2-W global costmap loads the static trinary map; local costmap uses temporal ObstacleLayer only. No InflationLayer in either production configuration. Local raw costs are free/occupied; unknown is traversable by planning policy, not an observation proving free space. Keep generic Nav2 layer implementations for ABI/API compatibility; do not instantiate unused layers.
- Global NavFn remains a centre-cell guide planner with allow_unknown=true; no claim of whole-body global feasibility. TEB validates its padded physical footprint against actual lethal squares, including polygon interiors and map bounds; do not reject unknown or soft costs solely by their numeric value. The 0.20 m TEB obstacle distance is an optimization target, not a certified hard clearance.
- Keep the physical 0.70 x 0.43 m footprint distinct from 0.05 m padding, and retain Map Editor task-client boundaries.

## Local costmap temporal-observation constraints

- A rolling local ObstacleLayer using PointCloud2 marking and raytrace clearing should normally retain its obstacle grid and let fresh clearing rays remove stale cells. Do not enable clear_before_update while replaying a multi-second ObservationBuffer history: each update can re-mark old odom-frame returns at the robot's previous positions and create a trajectory-shaped ghost trail.
- For Go2-W, use the opt-in single PointCloud2 temporal_evidence mode with observation_persistence=0 and legacy point_count_window_s=0. Accumulate hit counts in a bounded per-cell time window, not cached clouds. Only a strictly newer fresh scan may add evidence; unobserved occupied cells remain occupied. Marking vetoes clearing in its occupied height band in the same frame even below the marking threshold; pending hits remain protected in their promotion frame. Clear only after distinct height-compatible free-ray observations, excluding the return endpoint; no timeout-to-free. Move evidence with the actual rolling origin and invalidate readiness on map reset. Do not blindly clear the current padded footprint. Optional self filtering must use the acquisition-time 3-D base transform, physical footprint and measured body Z bounds; keep disabled until those bounds are calibrated. Never suppress returns based solely on XY footprint. Stale scan/TF means costmap not current; never bypass controller collision checks. Parameters are engineering initial values, requiring density, dynamic obstacle, trail, and NX latency validation.


## Map Editor navigation responsibility

- Map Editor is a task client: verify connection, selected map identity, selected mode, localization reception, action availability and finite goal coordinates. Do not duplicate the planner's unknown-space policy or use preview/static/live grid free-cell status as a mandatory gate. A fresh authoritative global costmap may veto a hard collision, out-of-bounds or invalid/frame-mismatched snapshot. Missing/stale preview is not a veto.
- Allow a new goal after the previous Action is accepted; NetNavigator owns mission preemption, child cancellation and generation isolation. Do not treat termination of a CLI process as cancellation. Older goal feedback must not overwrite the newest request status. Do not send another request while the current one is awaiting acceptance.


## MID360 rear onboard-object crop

- The authoritative Go2-W base_link→livox_frame mount is xyz=[0.18, 0, 0.60] m, rpy=[0, 0.4188790 rad (approximately 24 degrees), 0], pending physical verification. Keep livox→imu calibration unchanged. Do not use mount adjustment to hide collision failures.
- The local temporal ObstacleLayer supports an explicit bounded sensor-frame crop: livox_frame min=[-0.15,-0.075,-0.15], max=[0,0.075,0.15] m. Transform the scan at its acquisition timestamp via TF once; discard masked returns before either marking or clearing evidence. No entire rear-sector exclusion, no changes to raw driver, SLAM or global planning; missing crop TF makes the layer not current. Changing crop settings requires lifecycle reconfiguration and rebuilding local evidence while stopped. The box is an initial measured-dimension approximation; confirm location and retained nearby obstacle detection on hardware.

- The sensor-fixed rear crop is executed in ObservationBuffer on original scan records BEFORE height filtering and before any marking/clearing evidence. [SELF_CROP] reports raw, self_cropped and after_height counts at INFO level. Never repeat the crop on the already filtered cloud. A failed crop transform must not refresh observation freshness.

- Local temporal clearing uses the same timestamp/origin as marking, but retains the self-cropped scan before the obstacle height filter. Ground and above-band returns contribute only physically traversed ray evidence, not marking. Each observed 0.10 m odom-Z band accumulates independent free evidence over distinct fresh scans; a column stays occupied until all retained bands clear. Use exact XY ray entry/exit intervals intersected with actual Z bands; never expand a ray into neighbouring height bands. Preserve per-band hit veto, endpoint margin, rolling shifts and no timeout-to-free. The maximum gap between distinct free frames scales 1/2/4/6x at <=5/10/20/>20 m sensor distance; no missing observation is a free vote. Validate latency and obstacle retention on NX before live navigation.

- Go2-W measured static four-foot envelope is 0.70 x 0.43 m about base_link, with 0.05 m padding in both costmaps. Verify the dynamic foot sweep and 0.60 m LiDAR height before live operation.

## TEB local planning

- TEB is the sole deployed controller; use the pinned TU Dortmund Humble implementation (630a22e88dc9fd45be726a762edbb5b776bef231). Do not restore RPP, local Theta* or PathHysteresis. Retain NavFn, straight planner and future global route providers.
- Only occupied cost 254 cells enter TEB as square-cell obstacles for the convex polygon residual; retain signed penetration and exact Euclidean separation. No converter runtime plugin, external obstacle velocity prediction or costmap inflation. Unknown cells are traversable, outside-map cells are not. Do not discard real obstacle evidence when unseen.
- Preserve FollowPath (position goal) and FollowTarget (pose goal), control-cycle TF timestamp and planar projection, freshness, stop gate, current/trajectory/command footprint checks. TEB optimizes the finite local guide (3 m measured Go2-W configuration), never treats its endpoint as mission completion. No additional TF publishers.
- NX baseline 25 W, 8 cores; Go2-W controller frequency is provisionally 10 Hz (previously 20 Hz) to reduce competition with FAST-LIO; preserve 4x3 solver iterations, local costmap update frequency and all safety geometry/freshness checks. This reduces control and safety re-evaluation cadence as well as TEB optimization cadence; validate braking response and tracking in a controlled environment; keep Homotopy disabled until bounded topology search is validated. Validate p95 end-to-end latency, full trajectory feasibility, obstacle retention, local goal advancement, unknown traversal and stale-data stop before hardware navigation.
- TEB topics: global_path (upstream mission guide), teb_global_plan (TEB's retained guide), teb_candidate_plan (may be infeasible), teb_local_plan (passes TEB checks), teb_poses, teb_markers, teb_feedback. Local costmap may publish lethal_obstacles (OccupancyGrid) when publish_lethal_obstacles=true: exactly cost 254 -> 100, soft/inscribed -> 0, unknown -> -1; use this for RViz lethal-cell display, not the full costmap topic. Preserve historical audit docs as historical only.

- Temporal obstacle validity is the last successfully merged acquisition-time observation, not an "update in progress" flag. Keep the previous committed validity only while its original scan age is within the existing threshold; invalid observations, resets, and missing required transforms invalidate it. Use atomic layer status and per-call aggregate status; commit new validity after the master costmap merge, without refreshing duplicate scan timestamps. Preserve controller freshness/stop thresholds. Diagnose [CONTROL_SNAPSHOT_EXPIRED] by stage, pose age before/after, elapsed time and costmap current; never remove the safety gate to resolve a timing issue.

- Keep the physical measured polygon distinct from costmap padding in configuration; when segment mode is enabled both unary/binary optimization and hard checks use the actual padded costmap polygon. Use actual lethal cell squares and signed penetration for optimization, not unsigned point-to-edge distances. Never weaken hard checks to fix optimization. Never shrink the guide in response to planning failure; preserve the server mission goal and rebuild automatic via points from the retained complete guide. Publish finite optimized candidates before feasibility checks and clear old accepted paths on TEB failures; they do not imply final ControllerServer command acceptance.

- Go2-W TEB heading alignment precedes optimization for rearward local guides. Preserve local forward-guide sampling, enter/exit angular hysteresis and stable rotation direction. Separate settling from turning with filtered speed hysteresis, continuous raw+filtered low-speed confirmation, immediate raw hard-stop and opposing-yaw protection; reset on direction changes, collision, new task/correction and excessive cycle gap. All motion gate thresholds are startup YAML parameters shared by FollowPath/FollowTarget; validate their ordering and finiteness, do not silently change live values. Keep zero linear command and configured angular cap/ramp. Independently check the complete remaining turn geometrically in angle space and the ordinary command sweep; a blocked turn stops through ControllerServer. Never bypass freshness, collision or velocity permissions. Clear the band at entry/handoff, preserve final goal semantics and avoid resetting direction on ordinary reprojection. Keep existing lookahead and optimizer weights unchanged. Initial motion thresholds require hardware validation; no automatic detour or alternative rotation selection is introduced.

- PCD navigation uses the latest local odom->base_link pose (max_pose_age remains 0.3 s), and a separate authoritative committed map<-odom correction snapshot. The correction observation stamp is the original accepted NDT sample; validity is bounded by both its backend deadline and controller max_global_correction_age (2 s by default). Revocations on map reload and relocation start/failure/cancellation carry a new epoch. Never use an expired correction, silently fall back to cached map TF, refresh its observation time, or add TF broadcasters. The controller projects the mission guide exactly once per cycle; TEB uses that same guide, retains its pruned prefix on ordinary updates, and resets the band and goal-checker latch on a new epoch or correction jump. Check pose, correction and costmap independently before and after computation, preserve stop/permission gates. Static GPS and grid/AMCL keep existing behavior. Do not weaken the odometry age threshold to tolerate delayed global localization.

- TEB path progress is matched once on the projected local guide by nearest segment projection. Retain the real source prefix index and fractional segment progress across ordinary updates; only new plans or correction resets reacquire the whole route. Equal-distance matches prefer earlier progress. `global_plan_prune_distance` now bounds forward arc-length advancement per tracking cycle (positive metres, default 1 m), not a radius for first-point selection. The synthetic anchor substitutes its source vertex, never shifts the local goal index; heading alignment and automatic via points use the remaining ordered guide. Preserve original mission endpoint, snapshot timestamps and all collision/permission gates. The initial reacquisition may still need route disambiguation at nearby parallel branches; validate crossing, U-turn, goal, replan and correction-reset cases before hardware use.

## FAST-LIO task scheduling, first isolation stage

- The ROS ingress callback group only moves original LiDAR/IMU messages into a bounded, ordered mailbox. The mutually exclusive estimator/default group alone owns preprocessing, all normal/recovery sensor buffers, IMU propagation, filter/covariance, ikd-Tree, dynamic clearing, odometry and map services. Drain by swapping the mailbox under its short lock, then process outside it; do not acquire estimator or buffer locks from ingress. Existing estimator-before-buffer lock order and scan/IMU commit rules remain unchanged.
- Initial raw mailbox and normal processed queue limits are 20 LiDAR and 1000 IMU messages each (engineering limits, not a byte bound). Any overflow latches an explicit scheduler fault, rejects further input and stops fresh odometry/cloud output; restart is required. Do not silently evict uncommitted IMU or resume across an unknown gap. A valid output already in flight retains its actual observation stamp. Existing DDS QoS, IMU hard-gap safeguards and recovery quality/timeout rules remain.
- Optional `scheduler.async_preview_publish` (enabled in MID360 profile, false elsewhere) moves registered world/effect preview conversion and ROS publication into a separate mutually exclusive group using a deep-copied cloud and matching pose/stamp. Keep only one pending preview, count replacements, invalidate on recovery/fault, never expose mutable estimator buffers. Odometry, map accumulation/save and path stay on the estimator owner. With `scheduler.async_body_publish` explicitly enabled, the IMU-frame registration scan is converted using the same posterior and moved as an immutable complete message to a separate one-slot worker; its header stamp and frame are copied from the paired Odometry stamp and child frame. BEST_EFFORT depth 1 in that mode; disable it (and async preview for world clouds) for workflows requiring every sample. In-flight preview may complete with its original stamp; do not use preview as an authoritative localization input.
- Use the bounded three-worker ROS executor, normal ROS shutdown and RAII for sensor-buffer locks. No independent writes to estimator state, no additional TF, no changes to IEKF/deskew, scan timing or filtering parameters. [FAST_LIO_SCHED] reports ingress queue peaks, callback-to-owner waiting, drain/estimate/cycle maxima, odom publication age and preview replacement count every five seconds; these are not DDS arrival timestamps. Validate with replay, TSAN/integration tests and NX under load before hardware navigation; the standalone mailbox test does not prove whole-node race freedom.

- TEB obstacle association may use a conservative spatial broad phase only for the exact optimizer polygon / GridCellObstacle combination (padded in segment mode). Bound by polygon circumscribed radius + maximum cell half diagonal + max(force inclusion, cutoff, 0); retain original index order and exact signed distance, left/right ties, dynamic obstacle handling, weights and hard collision checks. Unsupported geometry falls back to the original full scan. No shared index across controller instances or cycles. [TEB_ASSOC_PERF] is a sampled graph-build statistic; [TEB_OPT_PERF] aggregates outer iterations; [TEB_STAGE_PERF] and [TEB_COSTMAP_PERF] report sampled wall-clock stages, including lock waiting. Throttled diagnostics are not full-cycle percentiles.
- ControllerServer must notify the optional CommandRejectionAwareController interface if a computed command is rejected by post-computation snapshot/finite checks or cancellation. TEB defers band/ramp reset to its next valid control cycle on the serial controller path; preserve mission, monotonic progress, direction latch, recovery timers and stop/freshness checks. Do not change Controller's base vtable or bypass stop publishing. Validate with source-unified rebuild and replay before hardware operation.

- In the deployed sole temporal ObstacleLayer, TEB soft obstacle optimization consumes the latest committed acquisition's confirmed lethal hit cells plus the bounded actual collision feedback, not a full traversal of historical lethal cells unseen in that acquisition. ObstacleLayer builds a sorted world-coordinate snapshot from its existing per-scan hits; TEB copies it under master->layer lock order and validates each cell against the current master grid, then releases locks before creating optimizer obstacles. Empty fresh scans are valid; stale/missing snapshots stop computation, never fall back to old observations. For mixed or unsupported layer configurations preserve legacy extraction (temporal-source-only configurations require a valid snapshot). No change to history evidence/clearing or hard footprint/trajectory/command sweeps; retained lethal cells still block unsafe commands. This deliberately changes soft obstacle selection, so a path may require replanning around retained cells that are not in the latest scan. No new YAML thresholds; preserve existing configuration.

- TEB visualization is diagnostic only. The serial control/lifecycle owner captures complete value-message batches; the dedicated worker per controller instance publishes them with the existing topic names/QoS, without touching mutable optimizer, footprint, config or costmap data. Keep one pending batch plus one in-flight batch; replace pending frames instead of waiting for DDS. Never hold the mailbox mutex during publishing or destruction of replaced payloads. Stage candidate before feasibility and clear candidate/local/poses on the corresponding failure paths; accepted paths mean TEB feasibility, not final server command acceptance. An in-flight old diagnostic batch can complete with its original header stamps, including across controller selection; visualization is not an authoritative control input. On deactivate drain a final clear batch and join before publisher deactivation; cleanup/destruction closes and joins before releasing publishers. Lifecycle join may wait for middleware publication, but no control-cycle join or publication. [TEB_VIS_ASYNC] reports worker-side batch publication wall time and replacements. Keep measured Go2-W dt_ref=0.35, dt_hysteresis=0.1 and lookahead=3.0; preserve all other configuration and safety gates.

- On ControllerServer deactivation, publish zero velocity after stopping its action loop and before joining diagnostic workers; keep the existing final zero publication too. No new blocking diagnostic joins on the active control path.

- TEB collision feedback supplements the current-scan soft optimizer input only with previously blocking lethal cells returned by trajectory feasibility checking. Store at most 64 world-coordinate centers per controller (deduplicate/refresh recency, evict oldest if full), revalidate each against the live master grid under its existing mutex, canonicalize centers, and remove cleared/out-of-map entries. Merge without duplicate obstacles and keep existing radial extraction bound. No scan of historical cells, no occupancy edits, no independent TTL or clearing policy. Reset on materially new mission endpoint, localization correction reset, deactivate or cleanup; retain on ordinary reprojection and infeasible band reset. Preserve the measured physical footprint and hard-check padding, command sweeps, optimizer weights and stop gates; segment mode uses the padded polygon for optimization. [TEB_COLLISION_FEEDBACK] reports input membership (not proof of an associated graph edge), [TEB_COSTMAP_PERF] reports feedback counts; logs remain throttled. This does not guarantee a feasible detour; do not claim a resolved local minimum from feedback alone. Rebuild all affected TEB code from source; preserve measured YAML.

- TEB must retain the complete transformed global-plan segment on every planning cycle. Do not shrink/truncate it in response to infeasible trajectory, optimizer failure, divergence, command extraction failure, or consecutive failure counters. Local guide length starts at `max_global_plan_lookahead_dist` with existing map/transform bounds; the collision-driven extension described below is the only additional length adjustment. Keep hard feasibility and command-sweep checks; failures still stop/throw as before. Oscillation recovery is a separate behavior and remains enabled/configurable. The obsolete `shrink_horizon_backup` and `shrink_horizon_min_duration` fields/ROS parameters are removed. Use the user-provided Go2-W parameter file as source of truth, including `weight_obstacle=300.0`, `weight_inflation=1.0`, and `weight_viapoint=1.0`; preserve all other supplied values.

- Go2-W TEB segment obstacle mode (`segment_obstacle_constraints: true`, startup-only) uses the actual padded costmap polygon for unary and binary optimization edges and existing hard checks. Keep physical YAML fallback footprint and all existing distances/weights unchanged; `min_obstacle_dist` now applies outside the padded polygon in this mode. At every outer graph build, sample interior poses with shortest-angle interpolation and the half-grid corner-displacement bound (at least one interior sample for nonzero segments; reject invalid or over-256 interval segments). Reuse the conservative spatial index, include candidates within the footprint/cell radius plus the residual association range and a one-step association buffer. Select one worst interior sample per segment/obstacle; retain every contact/penetration candidate and every revalidated collision-feedback candidate within association reach, then at most one ordinary nearest candidate per robot-relative bearing sector (8 sectors). Freeze alpha during LM and rebuild on the next outer iteration. Reuse existing obstacle/inflation weights and weight adaptation, never add state vertices or multiply per-pair weight by the sample count. [TEB_SEGMENT_PERF] measures a sampled graph build, not the entire control cycle. This is sampled soft optimization, not continuous collision certification. Keep all hard trajectory, rotation and command checks, current-frame plus feedback obstacle input, and the full guide unchanged. Reject dynamic changes to startup-only segment/footprint/legacy settings in this mode; use costmap footprint as source of truth. No new build directories.

- Segment association precomputes each virtual world polygon once per graph segment; signed-square distance is reused for all candidates. `[TEB_SEGMENT_COLLISION]` audits actual last-graph binary edge counts by collision-cell world center and segment index, with the frozen graph alpha (not a claim that final optimized samples are all safe). The shortest-angle branch, including exact pi tie, is shared with hard trajectory interpolation; all safety sampling thresholds and lethal-cell semantics remain unchanged.

- Segment sparsification only removes redundant ordinary non-contact binary edges. Bearing at the worst sampled pose is a heuristic, not an exact gradient. Keep all sampled contacts and revalidated feedback cells within the existing association reach, including those already present in current scan input. Do not cap protected edges, alter weights, skip geometry samples, remove unary edges, or change hard checks. Preserve original candidate order for graph insertion; stable index breaks equal-distance ties. `[TEB_SEGMENT_PERF]` additionally reports relevant, contacts, feedback_only, ordinary, pruned; contacts and feedback_only are disjoint. Keep controller 10 Hz and all existing YAML values; validate NX latency and feasibility in replay/controlled hardware before normal operation.

- Diagnostic-only wall/thread CPU stage probes: identical `nav_stage_probe.hpp` copies in FAST_LIO, lio_backend, nav2_util (the last shared by TEB and ControllerServer); no new dependency or worker. Bounded checkpoints report the slowest invocation per thread/callsite window (nominal 5 s, slow windows at most once/s), counts, mean and p95 wall time, and same-invocation wall/CPU breakdown. CPU clock measures calling thread only, not OpenMP worker total; wall-minus-CPU includes preemption and blocking, not proof of either. Parent and child probes overlap; do not add them. FAST-LIO covers normal estimation including publications and ingress drain; backend covers production localization match/frame/commit and dynamic worker, not legacy mapping/save; TEB covers control/obstacle/optimizer including existing logs and display cleanup. ControllerServer covers the outer active control loop excluding intentional rate sleep, and command processing including feedback/velocity publication. Probe report itself can add latency, so compare overhead on target. Early returns may be incomplete; report's own log is excluded but enclosing probes see it. No changes to scheduling, algorithms, safety, frequencies, YAML or build directory policy. Validate build and instrumentation overhead on target.

- Realtime publication isolation: MID360 opts into async body publication, max observation and mailbox age <=0.30s; drop old/replaced pending samples, invalidate generation during recovery/fault, count stale/replaced/errors, never renew stamps or read estimator state in worker. In-flight publication cannot be withdrawn; downstream exact pairing and freshness remain mandatory. No odometry/TF or map integration moved off estimator. Real launch `cmd_vel_nav_raw` is now TwistStamped, with original frozen pose observation stamp and base frame; update ControllerServer + navigation_velocity_gate together, no mixed legacy raw publisher. Ungated simulation retains Twist; gate output, mux, driver and remote control interfaces remain Twist and retain existing QoS. Gate checks source age <=0.30s and monotonic remaining budget on receive and every tick, rejects future/old/reordered commands, does not renew equal stamps, and zeros/revocation establish stop barrier. Do not use receipt or publish time as source stamp. Final controller snapshot validation before and after synchronous velocity publish; post-publish checks cannot undo an already sent command; gate validation covers only raw hop, downstream Twist is still unstamped. Action feedback is diagnostic, bound to original goal handle, one pending plus in flight, stale discarded, never hold SimpleActionServer update mutex during worker publish; clear on goal transitions; stop and join after zero on deactivate. Terminal action result/cancel behavior preserved; no async motion queue. Async diagnostic INFO/WARN queue is bounded 128, nonblocking try-lock enqueue, 32 slots reserved for WARN, report drops and original event steady/system clock ns; periodic RT diagnostics and probes only, critical lifecycle/fault logs remain synchronous. In-flight diagnostic output can lag, correlate by event timestamps/observation stamps instead of print time. No frequency, solver weights, collision geometry, or existing timeout relaxation.

- The body observation epoch is incremented at actual recovery state transitions before synchronous recovery logs, as well as invalidating the pending mailbox in the scheduler. Error/cancellation zero publication takes precedence over terminal logs/results. Timestamp testing must cover duplicate stamps, out-of-order data, future stamps, clock rollback and stop barriers; rejected old nonzero packets must not repeatedly move a stop barrier forward. `latest_worker_test` validates one in-flight/one pending semantics, replacement, clear, restart, and exception containment.

- Collision horizon policy: a lethal local endpoint or hard trajectory collision with a free current footprint can extend the next cycle's guide by 0.5 m (or to the next in-map source vertex if farther), at most 3 m extra beyond the configured base. No extension past the mission endpoint, map boundary, or cap. Preserve extension across ordinary reprojection/replans, reset on a materially new mission endpoint, correction reset, deactivate or cleanup; never truncate on failures. A failed cycle still stops/throws, and the next cycle builds its guide, via points, and obstacle input using the expanded range. Go2-W checks all optimized poses and interpolated segments; extended bands always receive full feasibility checking. The command sweep checks exactly one configured nominal controller period (10 Hz = 0.1 s), including current pose and padded footprint; keep heading rotation, timestamp and stop gates. This replaces the old minimum 1.5 s constant-command/braking-time extrapolation, not a verified braking or stale-command safety mechanism. Do not deploy for normal hardware operation until command latency, watchdog and braking safety are verified. No DDS, driver, gate, frequency, geometry or optimizer weight changes. [TEB_HORIZON_EXTEND] diagnoses extension. Rebuild the affected TEB package from the same workspace dependencies; no new build directories.

