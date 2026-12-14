# LIO 动态地图诊断与离线重建方案

## 当前阶段边界

本阶段保留 `lio_backend::build_static_map` 的生产判据，不改 FAST-LIO 核心、地图参数或实时局部代价地图输入。新增的逐帧栅格诊断默认关闭，只记录原有计算实际使用的 TF、点数与栅格更新计数。

真机采集使用 `scripts/mapping_diagnostics.sh`：它只接入已经运行的完整映射图，不启动驱动、SLAM、Nav2 或运动控制器；记录前检查必需话题并等待传感器、Odometry、去畸变点云和实时栅格的实际消息。脚本保留调用环境中的 ROS domain 和 DDS 配置，自动发现 Livox namespace，快照节点参数、QoS 与仓库状态，临时打开 FAST-LIO、OccupancyGrid、backend 诊断并在停止时恢复。它也提供运动阶段标记，便于把叠影时刻和慢/快直行、旋转、停稳阶段对齐。

现有 `scripts/debug_record.sh` 的 `slam_debug.launch.py` 启动 Livox 与 FAST-LIO 诊断链；本次采集需要完整映射图提供 `lio_backend`、`slam_occupancy_grid` 和 map TF，因此先由既定系统启动方式运行完整映射，再执行此录包脚本。

## 射线原点、端点和运动近似

### `build_static_map`

- 后端按云消息时间配对 Odometry 与 `cloud_registered_body`，并将云转成 IMU 帧后做 `voxel_size` 下采样，再存入关键帧。[backend_node.cpp](../src/external_pkg/slam/LIO/lio_backend/src/backend_node.cpp)
- FAST-LIO 对点去畸变后，把整帧点表达在扫描结束时刻的 `imu_link`，消息时间也是 `lidar_end_time`；发布的 `PointXYZI` 没有逐点 firing time。[laserMapping.cpp](../src/external_pkg/slam/LIO/FAST_LIO/src/laserMapping.cpp)
- `build_static_map` 对每个关键帧只计算一个雷达原点：优化位姿乘以现有静态 TF `imu_link <- livox_frame` 的平移。所有点都从这个扫描结束时刻原点射向端点。
- 端点是后端 `VoxelGrid` 生成的体素质心，不保证是原始激光回波。质心与某个原始点的最大几何差可接近 `sqrt(3) * leaf_size`；默认 leaf 为 0.3m 时约 0.52m，而清除射线的终点余量为 1.5 个体素、约 0.45m。因此边界场景中质心偏移可能改变射线经过的候选体素或让射线越过真实回波附近的保护区。

### `occupancy_grid_node`

- 节点在云消息时间查询 `map <- cloud_frame`、`map <- base_frame` 和 `map <- livox_frame`。新增诊断会逐帧记录这三组实际查询到的变换、查询目标/源帧和时间戳。
- 云端点使用 `map <- cloud_frame` 变换；射线统一从 `map <- livox_frame` 的平移开始。`cloud_registered_body` 是扫描结束时刻的 IMU 帧云，所以这仍是“整帧共用扫描结束时雷达原点”的近似。
- 实际运动中每个回波的雷达原点和朝向都在变化。单一扫描结束原点会使射线路径相对真实采集射线偏移，误把遮挡物后的区域记为空闲或把应清除区域保留；影响与扫描周期内平移/转动、雷达杠杆臂、物体距离和格子分辨率有关。当前输出已丢失逐点 firing time，仅凭 `cloud_registered_body` 无法还原逐点起点；原始 Livox 点云与 IMU rosbag 可供后续同版 FAST-LIO 离线重放或时间关联分析。
- 栅格节点直接使用消息里的点，不做后端三维体素质心下采样。它按 `base_frame` 中的点高统计低于 `z_min`、高于 `z_max` 和通过高度带的数量；这项过滤不是地面平面拟合。

### 新增逐帧诊断

当 `/NS/slam_occupancy_grid` 参数 `diagnostics_enabled` 设为 `true` 时，节点发布 `/NS/slam/occupancy_grid_ray_diagnostics`（`std_msgs/String`，JSON 文本）。每条记录包含：

- 云时间戳、frame、端点来源和实际用于点云/雷达原点/高度过滤的 `map <- cloud`、`map <- lidar`、`map <- base` TF；诊断开启时还记录可用的 `map <- odom`、`odom <- base`，包含 TF 查询时间、返回时间和查找耗时；
- 地图坐标下的雷达射线原点、原点是否落在栅格内；
- 是否实际执行点高筛选和射线遍历；原点在栅格外时 `processing_result` 标记跳过原因，此帧点数统计未执行而不是“零个输入点”；
- 输入有限/非有限点、低于/高于高度带和通过高度带点数；
- 高度带端点地图坐标包围范围、栅格内/外端点数；
- 每帧自由格更新次数、命中格更新次数、栅格更新序号、队列等待/TF 重试及处理耗时；无 TF 而丢弃的云另发 drop 事件。

每个被接受的云消息仍会被 rosbag 完整记录；逐帧诊断提供原点、来源和计数，原始端点坐标可由 bag 中的 `cloud_registered_body`、TF 与时间戳重算。该发布默认关闭，不改变 OccupancyGrid 的点筛选、射线遍历或 log-odds 更新。

## 合成测试覆盖

`tests/check_lio_backend_runtime.py` 增加两个互相独立的旧体素场景：

1. 旧体素在前两帧被自身命中，之后至少五个关键帧的射线穿过该体素并在后方结束；CSV 断言确认它满足自由帧数和自由/命中比例门限。当前实现仍会保留它，因为邻域扫描把 `(0,0,0)` 自身当成“邻域命中”——这是待修复行为的确认测试。
2. 另一个旧体素从未命中，但旁边体素在两帧被命中，后续射线持续看穿旧体素。它应继续被邻域保护保留，避免未来修复时连同整个保护机制一起删除。

建议真机数据到位后再加阈值/性能测试，不用合成数据调生产参数。

`tests/check_occupancy_grid_diagnostics.py` 用固定 TF 和三个人造点检查实际射线诊断：验证 `map <- cloud`、`map <- lidar` 变换、低/高点过滤统计、射线自由格与终点命中计数，以及最终栅格中对应的自由/占用单元。

## 真实机器人采集流程

先确保当前建图链路已经由操作人员按既定流程启动。诊断脚本只验证图和收消息，再开始 rosbag：

```bash
./scripts/mapping_diagnostics.sh start --output ~/slam_debug_data
# 按采集流程在每个阶段手动标记，不会发布运动目标：
./scripts/mapping_diagnostics.sh mark stationary
./scripts/mapping_diagnostics.sh mark slow_straight
# 采集结束后安全刷新 rosbag 并恢复诊断参数：
./scripts/mapping_diagnostics.sh stop
```

脚本默认从当前 Livox 话题发现 namespace；只有 namespace 已确认时才传 `--namespace <实际名称>`。

录包话题包括原始 Livox 点云与 IMU、`cloud_registered_body`、FAST-LIO Odometry、实时 `slam/occupancy_grid`、`slam/map_pose`、TF/TF static、FAST-LIO/OccupancyGrid/backend 诊断、后端状态，以及存在时的局部 costmap。保存地图时，backend 诊断还会在新 map session 目录输出 `static_voxel_evidence.csv`，记录每个候选体素的 hit/free keyframe ID、邻域保护与保留/清除决策。

建议在一次可复现的行走建图过程中保持正常采集，不为诊断额外启用运动控制器。重点对齐出现叠影时刻前后的：云消息 stamp、`map <- cloud` 和 `map <- lidar` TF、雷达原点移动量、端点包围范围、自由/占用更新量、TF 队列超时/丢弃计数，以及实时栅格变化。不要仅凭 RViz 的最终静态截图判断原因。

## 关键帧持久化格式（设计）

新增只读归档目录建议采用 `lio_keyframe_archive_v1/`，并在主机端离线处理前校验 manifest 与每个文件的 SHA-256：

```text
lio_keyframe_archive_v1/
  manifest.yaml
  keyframes/000000.pcd ...       # 去畸变 IMU-frame 云；保留原采样版
  keyframes_downsampled/....pcd  # 可选，精确复现当前 backend 输入
  raw_sensor/                     # 对应时段 rosbag2，含 Livox offsets 与 IMU
  graph/poses.csv                 # stamp、原始位姿、导出时优化位姿
  graph/edges.csv                 # 顺序边、回环边、先验边及权重/来源
  config/                         # FAST-LIO 与后端有效配置快照
  checksums.sha256
```

Manifest 应固定记录：frame 名称、`gravity_aligned_*` 地图约定、单位、坐标 datum/parent map ID、关键帧索引和 stamp、点云 frame、FAST-LIO/后端提交与 dirty 状态、真实静态 TF（`base_link <- imu_link`、`imu_link <- livox_frame`）、外参配置路径与内容 hash、下采样/地图过滤配置及输入 rosbag 关联。所有点云仍在已有 `imu_link`，所有位姿和图约束仍使用现有 map/odom/imu 约定；不增加 frame、坐标补偿或独立定位结果。

为了可在后端退出后重新优化，约束档案不能只写当前 `optimized_poses.txt`：必须在 Ceres 求解前持久化完整边测量、边类型/权重、先验位姿、鲁棒核参数、固定锚点和求解配置。离线结果再写新的 `optimized_poses.csv`，原始档案不可覆盖。

当前 `Keyframe.body` 在后端内存中已下采样，未逐关键帧落盘；单独的 `optimized_poses.txt` 不足以重建。为避免 NX 长期持有更多副本，可按关键帧分块压缩写盘并只保留一个临时块；原始 rosbag 保存传感器证据，去畸变关键帧云支持复现后端点云输入。由于去畸变发布云没有逐点 firing time，若要研究扫描内运动射线，应通过原始 LiDAR/IMU bag 与该次 FAST-LIO 配置重放，而不能虚构逐点时间。

## 离线重建工具（设计）

建议主机端命令接口：

```text
lio_map_rebuild --archive ARCHIVE_DIR --output NEW_MAP_DIR [--verify-only]
```

处理阶段：

1. 校验版本、hash、时间戳、点云 frame、TF 静态外参和地图坐标约定；拒绝缺字段或不匹配归档。
2. 读取图约束并用与后端相同的因子、锚点、权重和鲁棒核重优化位姿；或显式选择复用归档中的优化位姿。写明选择及求解统计。
3. 将**同一组最终位姿**应用到点云和传感器原点，调用与生产 `build_static_map` 共享的体素证据实现生成静态 PCD。当前阶段不改这个算法；后续只有基于真机证据，才单独评估多视角独立性与 DDA。
4. 从同一批优化后的关键帧、同一高度筛选语义和同一射线证据生成 2D OccupancyGrid：保留静态障碍的格为 occupied；有真实射线可见自由证据且没有保留障碍的格为 free；其余为 unknown。不得从“没有点”或未观测区域推断 free。
5. 原子写入新版本目录，包括 `optimized_map.pcd`、最终 `map.yaml/map.pgm`、优化位姿、证据统计、输入/参数 hash 与地图坐标元数据。绝不覆盖源 PCD 或实时预览图。

主机端离线重建是 NX 资源预算的主要卸载点。NX 只需保存/同步关键帧块、原始 bag 和配置；实时局部 costmap 仍订阅原始 LiDAR 点云并按原配置做 marking/clearing。任何离线过滤结果都不替换动态避障输入。

## 最终 PCD 与导航栅格共用几何的最小实施方案（本阶段只评估）

### 已确认的代码路径

- lio_backend 的 optimize_and_save_map 在保存服务内建立回环边并运行 Ceres；运行过程中的 slam/occupancy_grid 仍由 occupancy_grid_node 按 FAST-LIO 实时位姿累积射线，不经过历史关键帧重投影。因此，服务调用之前出现的在线叠影不能归因于这次保存服务里的回环优化。
- 保存服务用 Ceres 更新后的 Keyframe.optimized 调用现有 build_static_map()，并写 optimized_map.pcd。该函数的关键帧采样、已有静态体素命中/自由证据和筛选条件在本方案中保持不变。
- 同一次保存又将 latest_grid_ 原样传给 save_occupancy_grid()；这张栅格没有用 Ceres 后的历史位姿重算，因而与 PCD 的几何基准可能不同。
- go2w_nav2.yaml 的全局 static_layer.map_topic 是 map，namespace 重写后为 /<ns>/map。lidar_mapping.py 不启动 map_server；network_nav.py 在之后加载已保存的 map.yaml 时才启动 map_server。
- map_editor 默认同时订阅 /<ns>/slam/occupancy_grid（实时预览）和 /<ns>/map（静态地图）。两类消息目前都进入同一张 live map image，后到的消息会替换前一张；所以单独发布一张最终图还不能保证后续实时消息不会把显示切回旧几何。现有 map_editor 已按完整消息替换图像，并实际应用地图 origin 的 yaw；没有对地图图像再查 TF。机器人位姿层则分别使用带消息时间的 slam/map_pose 和 200 ms 周期的 latest map <- base_link TF。

### 推荐的最小生产修改

保存服务成功完成 Ceres 和现有 build_static_map() 后，再在同一保存目录重建 nav_msgs/OccupancyGrid，并用这张新栅格写 map.pgm/map.yaml。实时 slam/occupancy_grid 继续只作为预览，保存流程不再将它当最终导航地图。

重建使用同一组 Keyframe.optimized、后端内存中的历史 Keyframe.body、现有 imu_link <- livox_frame 静态外参和当前 occupancy grid 的 resolution、宽高、origin。点、LiDAR 观测原点和历史射线必须经过完全相同的优化位姿；地图 frame 继续用现有 map，不加 frame、倾角补偿或新外参解释。

栅格分类按以下顺序定义，避免占据和射线清除互相矛盾：

1. **占据**：只将现有静态体素筛选后实际写入 optimized_map.pcd 的体素投影为 occupied。用与预览相同的二维 resolution/origin 和高度筛选约定；每个保留点/体素中心映射到一个二维 cell。若被点占据的 cell 同时收到自由射线，occupied 优先。临时点、筛掉的体素不能单独制造 occupied cell。
2. **自由**：从每个历史观测的优化后 LiDAR 原点，沿对应端点的水平射线更新经过的 cell，端点 cell 不由该条射线标为空闲。射线使用与现有筛选相同的 Keyframe.body 数据和端点；保留点云中没有对应静态障碍的已观测射线段才可成为 free。
3. **未知**：未被有效射线观测、也没有保留静态障碍投影的 cell 保持 unknown。没有回波或没有关键帧覆盖不等于自由。

实现时保留 build_static_map() 的决策代码，只将它输出的保留体素/点及已有 static_voxel_evidence.csv 关联信息提供给栅格投影。为复用当前“点相对 base_link 的 z_min/z_max”定义，障碍高度判断要利用各关键帧优化位姿和已有 base_link <- imu_link 静态关系；对旧地图中没有本次关键帧来源的点，必须明确其 map 高度基准，不可悄悄改用不同的 z 语义。

最终 OccupancyGrid 使用与 PCD 相同的 map frame 和水平坐标基准；保存分辨率、origin、大小、筛选参数、占据/自由/未知 cell 数、静态体素证据 hash，并原子写入 optimized_map.pcd、map.pgm、map.yaml。验收时逐个检查：高度筛选范围内的 PCD 投影落在 occupied cell；没有 occupied cell 与自由分类冲突；未观测区域仍为 unknown；图像/y 轴反转和地图 origin 变换可还原回相同 cell。

实时重建成功后，后端以 reliable + transient-local QoS 将完整最终 OccupancyGrid 发布到 /<ns>/map。这是现有 Nav2 全局静态层订阅的话题；lidar_mapping 模式没有 map_server 与它竞争。map_editor 收到该来源后应切换到 final-map 优先状态，完整替换旧地图，并忽略后续 slam/occupancy_grid 预览直到下一次显式开始新建图/清除最终图。新建图前继续显示实时预览。后续 network_nav 启动时，Nav2 map_server 从保存的 map.yaml 发布同一地图到 /<ns>/map。发布与文件保存应在 PCD、PGM、YAML 全部成功后发生，避免显示半成品。

### 关键帧密度和静态筛选风险评估

当前选帧规则为“与上一关键帧的平移距离达到 1 m 或旋转角达到 0.25 rad”。它只保证被选择帧间至少跨过一个阈值，不保证射线在二维 cell 上连续覆盖；快步态、转向、时间戳/里程计跳变可能产生更大的实际间隔。最少 3 帧 hit 条件也可能滤掉短暂只从少数视角看到的真实墙角、细杆或远距离结构；当前规则不应仅凭保留比例判断对错。

先用诊断输出评估而不改阈值：对每个 keyframe 统计相邻平移/转角、阶段、射线覆盖 cell 和关键帧间距；用 static_voxel_evidence.csv 逐体素查看命中帧、自由帧、邻居保护及排除原因；按运动阶段分别统计独立静态墙面的漏保留比例、PCD 点数/厚度和 free/unknown 覆盖。用墙面/固定目标作为实测对照，列出被 3-hit 条件排除但在多个相邻原始扫描中可见的体素。密度不足时先将空洞保留 unknown；是否将未选帧的 cloud_registered_body 与 Odometry 一起归档，并在优化后关键帧间插值 map<-odom 校正来补齐射线，留待证据评审，不在本阶段擅自增加实时算法或放宽筛选门限。

### NDT 回环证据

只对保存服务触发的候选记录 NDT convergence、fitness、源/目标点数、现有 fitness/位姿变化拒绝条件及诊断用重叠率；重叠率不参与当前接受判定。离线按错误回环/正确回环样本比较 fitness、重叠率、位姿修正和 Ceres 前后轨迹。仅当真机数据出现低 fitness 但几何重叠不足或错误回环被现有边界接受的样本，再提出额外几何一致性门限；本阶段不改回环判据。

上述改动应在完成真机数据采集和本节离线评估后单独实施；当前提交保留 live preview，并明确标注保存栅格仍是旧的实时快照，不声称 PCD 与它已对齐。

## 多视角与 DDA 评估（暂不启用）

- 多视角独立性可先离线计算每体素观测方向、传感器基线和可见关键帧数，与现有 `hit_frames/free_frames` 并排输出。分析真机残留/误删是否集中在重复近视角后，再决定是否增加最小基线或方向分散门限。它不应把未观测体素变成 free。
- DDA 可将当前 `voxel_size * 0.5` 步长采样替换为精确的候选体素穿越序列，减少长射线哈希查询；但格边界、负坐标、端点余量、薄体素和遮挡语义须用独立几何测试比较。当前阶段仅做离线性能/差异评估，不改生产射线实现。
- 体素质心终点的偏移要用完整 `cloud_registered_body` 与后端下采样关键帧配对比较，统计每个原始点到质心距离、端点体素变化和被自由射线穿越的候选数。若偏差确实解释叠影，再讨论仅在离线清理中改用原回波终点。

## 当前真实数据状态

本次检查时，用项目 ROS helper 和继承的 DDS UDP profile 运行 `ros2 topic list --no-daemon --spin-time 5` 只发现 `/parameter_events`、`/rosout`；进程表没有 FAST-LIO、`lio_backend` 或 Livox。没有实际云、TF 或 OccupancyGrid 消息可读，因此尚未采集到真实机器人数据。运行时应使用实际机器人所在环境的 namespace/domain；本机当前设置不应被当作机器人所在 domain。

## 真机采集与本地离线分析操作

采集脚本要在能发现运行中 ROS 2 映射图的机器上执行，通常是机器人 NX。先将本次诊断代码部署并构建到该机器，重启映射节点后再采集。脚本不会启动驱动或控制机器人。若本地电脑能稳定访问相同 ROS domain，也可以在本地采集，但高流量点云会经过网络写入本地磁盘。推荐在机器人本机录包，停止后再把整个测试目录复制回本地分析。

NX 目前使用 `install/local_setup.bash` 的旧工作区时，采集脚本会从 `/opt/ros/humble/setup.bash` 加载 ROS，再加载工作区 overlay；有 `install_nx` 和有效 NX 配置时则使用 `deploy/nx/env.sh`。两种路径都保留当前 shell 已设置的 ROS domain 和 DDS 变量。若采集脚本是在本地静态检查后又更新过，应先从开发机同步最新版脚本到 NX 的 `scripts/` 目录；离线分析脚本留在本地运行。

映射和 map_editor 按日常流程启动后，在 NX 工作区运行以下命令：

    ./scripts/mapping_diagnostics.sh start --output ~/slam_debug_data
    ./scripts/mapping_diagnostics.sh mark stationary

每当实际进入一个阶段时，单独运行对应的 mark 命令，不要一次性连续执行所有阶段标签：

    ./scripts/mapping_diagnostics.sh mark slow_straight
    ./scripts/mapping_diagnostics.sh mark fast_straight
    ./scripts/mapping_diagnostics.sh mark slow_rotate
    ./scripts/mapping_diagnostics.sh mark fast_rotate
    ./scripts/mapping_diagnostics.sh mark normal_gait
    ./scripts/mapping_diagnostics.sh mark stopped
    ./scripts/mapping_diagnostics.sh mark loop_closure
    ./scripts/mapping_diagnostics.sh mark save_map
    ros2 service call /robot_1/optimize_and_save_map std_srvs/srv/Trigger '{}'
    ./scripts/mapping_diagnostics.sh stop

只在对应阶段开始时执行一次 mark；阶段命令只发标签，不发运动目标。可用 ./scripts/mapping_diagnostics.sh status 查看采集进程。开始时脚本会自动推断 namespace、检查必需话题确实收到消息、保存节点参数、QoS 信息和 Git 状态，并在采集期间打开诊断参数；停止时会中断并刷新 rosbag、恢复原参数、复制最新保存地图并记录 bag/csv 磁盘大小。每次测试目录位于 ~/slam_debug_data/map_diagnostics_YYYYmmdd_HHMMSS/。如果 start 使用了自定义 --output，后续 mark/status/stop 要加 --session 并传入脚本打印的目录。

示例中的 robot_1 要替换成实际 namespace。loop_closure 标签表示操作人员正在回到已建区域；当前后端没有在线回环，实际候选回环检测与 Ceres 只在 optimize_and_save_map 服务调用期间运行。save_map 标签应紧接着服务调用前记录；服务返回后再 stop，脚本才能复制本次最终 PCD/PGM/YAML 和体素证据。

停止后将整个 map_diagnostics_YYYYmmdd_HHMMSS 目录复制到本地。在本地工作区运行基础分析：

    python3 scripts/analyze_mapping_diagnostics.py /path/to/map_diagnostics_YYYYmmdd_HHMMSS

如果本地有 ROS 2 Python 环境和 rosbag2_py，脚本还会读取 bag 中关键帧云，关联 after-Ceres 位姿并比较 cloud_registered_body 与经图优化校正的 cloud_registered。对已知静态墙面，可指定 map 坐标系中的 XY 区域；可选指定 Z 高度范围，按测试阶段拟合平面并比较残差：

    python3 scripts/analyze_mapping_diagnostics.py /path/to/map_diagnostics_YYYYmmdd_HHMMSS \
      --wall-box X_MIN Y_MIN X_MAX Y_MAX --wall-z-range Z_MIN Z_MAX

分析结果写入 session/analysis/。report.md 和 metric_summary.json 汇总 P50/P95/P99/最大值及最大值时间戳；frame_correlations.csv 和 anomalies.csv 列出关联帧及逐帧异常；scan_imu_coverage.png、motion_map_correction.png、wall_thickness_by_stage.png 展示时间覆盖及运动阶段对照；pcd_grid_comparison.* 和 pcd_grid_overlay.png 比较 PCD 与当前保存 PGM 的 XY 投影；keyframe_sampling.csv、static_voxel_summary.json、static_voxel_excluded_candidates.csv 审计 1 m/0.25 rad 选帧与原有 3-hit 体素筛选；loop_ndt_candidates.csv 汇总保存服务触发的 NDT 候选。

普通 Python 环境可汇总 JSONL/CSV。PCD/PGM 图形对照需要 NumPy 和 Matplotlib；bag 点云几何比较及平面拟合需要与录制 ROS 2 发行版相同的 Python ROS 环境；安装 SciPy 时还会计算 body/registered 点云最近邻距离。缺少可选依赖时，基础日志统计仍会输出，并在报告中说明跳过项。

磁盘开销主要来自 MID360 原始点云/IMU 和两路逐扫描注册点云；不会录制累积型 FAST-LIO Laser_map。实际吞吐取决于点数、DDS 实现和机器人运动时的点云大小；本次用量记录在 meta/storage_size.txt。先查看 meta/environment.txt 的空闲空间，并用短采集测量每分钟实际字节数，再规划完整测试容量。当前 SQLite bag 未启用压缩，不要假设固定压缩率。诊断 JSONL 通过有界队列在独立线程落盘，写入或队列丢弃统计在 csv/writer_status.json。

FAST-LIO、occupancy、backend 和 map_editor 的 diagnostics_enabled 默认均为 false；关闭时不发布逐帧诊断事件，也不执行额外 TF 查询。采集脚本需要手动启动，所以默认映射启动不会写 rosbag 或诊断文件。关闭路径仍保留少量参数分支检查，不宣称指令级零开销。
