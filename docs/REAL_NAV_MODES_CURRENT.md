# 真机三种工作模式与 SLAM 能力

2026-12-01 修订。模式按定位与地图来源区分，不按室内或室外区分激光模式。

| `nav_mode` | 场景 | 定位与地图 | 任务/规划 | 当前状态 |
|---|---|---|---|---|
| `gps_navigation`（默认） | 室外 | PX4/MAVROS GPS 里程计 | 现有定点、巡逻、多点等基元，straight planner 和共用 controller_server | 沿用现有真机链路 |
| `lidar_mapping` | 室内或室外 | MID360 + IMU → FAST-LIO 里程计 + lio_backend 建图/定位；`map_path` 空则新建，提供旧 PCD 则定位后增量更新；保存为新版本 | `AreaSearch` ENU 矩形 → `SearchRegion` → co-search → FollowPath | 真机 bringup 已接线；2D 栅格转换已加入；硬件外参与运行效果待真机确认 |
| `network_nav` | 室内或室外 | PCD：FAST-LIO + lio_backend 旧图定位；2D：FAST-LIO 里程计 + 点云投影 LaserScan + map_server/AMCL | PCD 投影栅格 → Nav2 planner_server；或 PCT `.pickle` → 多层规划器；两者经 net_navigator → 共用 controller_server | 模式工厂与地图规划器已接入；需地图系初始位姿，真机效果未验证 |

`map_path` 是旧图 PCD 路径；`map_output_dir` 是新地图版本的父目录。
`map_directory` 是 `network_nav` 地图包目录。PCD 模式需 `optimized_map.pcd`/`map.pcd` 或显式 `map_path`，优先读取同目录的 `map.yaml` 及图像用于规划；没有 `map.yaml` 时投影生成临时二维规划栅格。栅格模式需 `map.yaml` 及图像。`map_source:=auto|pcd|grid` 选择定位来源；`auto` 优先 PCD。投影只把有地面点证据的区域设为可通行，障碍点覆盖为占用，其余保持未知。指定 `tomogram_path:=site_go2.pickle` 后使用同一 PCD 定位，在 PCT 多层可通行性与高度网格上规划三维路径，不启动二维 map_server/planner_server；地图和 PCD 必须共用坐标系，跨层目标须提供底盘高度 Z。局部控制仍基于二维代价地图，跨楼层行驶尚未经真机验证。
三种模式都沿用统一的速度门控和 `controller_server` 输出链；同一时刻只启动一个模式。LiDAR 模式不按室内/室外分叉。`lidar_mapping` 使用 ENU/map 坐标区域，不要求 GPS origin。FAST-LIO 的 `Odometry` 由 `nav2_input_bridge` 转成 `odom → base_link` TF；co-search 执行器按需中继到可靠 QoS 的 `/<ns>/odom`，供 controller 和原生搜索引擎订阅。旧图的 `map → odom` 校正由独立 TF adapter 发布。

## 启动组件与任务数据流

| 模式 | 实际启动或拟启动的模式组件 | 任务和控制流 |
|---|---|---|
| `gps_navigation` | MAVROS、odom relay、`nav2_input_bridge`、GPS 原点校验、straight planner、现有任务执行器 | GPS/点目标等现有任务 → straight planner → 共用 `controller_server` |
| `lidar_mapping` | FAST-LIO、`lio_backend` 建图后端、`slam_occupancy_grid_node`、TF 适配、`SearchRegion`/co-search、共用 `controller_server` | `AreaSearch` ENU 矩形 → `SearchRegion` → co-search → `FollowPath`；地图保存服务写新版本 PCD |
| `network_nav` | PCD 模式启动 FAST-LIO、`lio_backend` 定位及 TF 适配；2D 模式启动 FAST-LIO、点云转 LaserScan、AMCL；选择 `tomogram_path` 时启动多层规划器，其余使用 map_server/planner_server；共用 net_navigator、`controller_server` | `NavigateToPose` → 对应地图的 `ComputePathToPose` → 分段 `FollowPath`；本模式关闭 straight_planner |

三种模式的导航速度均设计为 `controller_server → cmd_vel_nav_raw → navigation_velocity_gate → cmd_vel_nav → twist_mux → go2w_driver`。`launch_real.sh` 默认只启动 Go2-W 和 MID360 驱动；`map_editor` 独立打开，三个标签页下发 GPS、雷达建图区域搜索、室内地图导航任务，并按需启动所选导航组件。编辑器的地图/位姿订阅不参与控制链。编辑器日志栏接收导航进程标准输出、任务反馈和 ROS `/rosout`。

```mermaid
flowchart LR
    S["MID360 点云 + IMU"] --> F["FAST-LIO<br/>连续 odom + 去畸变 body cloud"]
    F --> B["lio_backend<br/>关键帧 + NDT + 位姿图"]
    F --> G["slam_occupancy_grid_node<br/>实时 2D 栅格"]
    OLD["可选旧 PCD"] --> B
    INIT["旧图初始位姿 initialpose"] --> B
    B --> NEW["新版本 PCD + 优化轨迹"]
    B --> LOC["localized_odom + map_to_odom 数据"]
    LOC --> G
    G --> TOPICS["slam/occupancy_grid + slam/map_pose"]
    TOPICS --> EDITOR["map_editor<br/>2D 栅格 + 机器人位置 + 栅格原点"]
    LOC --> TF["外层唯一 TF 适配器"]
    TF --> NAV["地图规划 / controller_server"]
```

## SLAM 能力边界

- **新建图**：`lidar_mapping` 启动 FAST-LIO 里程计及 `lio_backend mode:=mapping`，且 `map_path` 为空；保存服务生成新的地图目录。
- **旧图增量更新**：`mode:=mapping` 且 `map_path` 指向旧 PCD；需先收到原始 odom 和同地图坐标系的 `initialpose`。后端对新点云逐帧 NDT 配准，已接收的新关键帧会扩展后续配准目标；配准失败的帧不写入。图优化固定旧图并约束新轨迹。保存时旧 PCD 被视为静态先验，反复观测为空闲且附近没有重复占用证据的旧体素可从**新版本**清除；新体素需反复观测为占用才加入。原始 PCD 不覆盖，临时障碍不写入新 PCD。
- **旧图定位**：`network_nav map_source:=pcd` 启动 FAST-LIO 里程计及 `lio_backend mode:=localization`；`initialpose` 给定地图系初始位姿后，NDT 持续输出 `map_to_odom`。`map_source:=grid` 使用已有 2D 栅格、LaserScan 投影和 AMCL，需要在地图系给 AMCL 初始位姿。2D 地图模式不使用 lio_backend PCD 定位，也不执行建图保存。`lidar_mapping` 使用旧 PCD 时会先定位再增量建图。
- **TF 所有权**：FAST-LIO 和后端都不发布 TF；外层适配器将有效校正变换接入导航。旧 PCD、栅格与 `initialpose` 必须处于同一地图坐标系。
- **实时 2D 栅格**：`slam_occupancy_grid_node` 将 FAST-LIO 的注册扫描和里程计投影为 `/<ns>/slam/occupancy_grid`，并发布同一地图坐标系的 `/<ns>/slam/map_pose`。已观测射线形成空闲/占用证据，未观测区域保持 unknown；旧图模式收到 `map_to_odom` 后才开始累积。栅格范围、分辨率和 `info.origin` 由转换节点参数定义，默认原点 `(-20,-20)`、分辨率 `0.1 m`、范围 `40×40 m`。它是实时观察栅格，保存的优化静态地图仍为 PCD；启动时不会把旧 PCD 自动恢复成栅格空闲区域。
- **栅格导出**：建图模式调用 `/<ns>/optimize_and_save_map` 后，在新地图目录内同步保存 `map.pgm` 与 `map.yaml`；要求实时栅格已有有效观测。编辑器“保存建图成果”按钮调用该服务。导出的是当前实时栅格，不会在后端最终位姿图优化后重投影全部历史扫描；发生回环校正时，应检查它与优化 PCD 的对齐情况。
- **地图编辑器**：工作区内的 `map_editor` 订阅上述两个话题，显示实时 2D 栅格、机器人位置/朝向和栅格原点。橙色十字与状态栏中的原点是 `OccupancyGrid.info.origin`，不是 GPS 地理原点。编辑器独立启动，当前未做真机 GUI 数据验证。

Livox ROS 2 驱动、FAST-LIO、后端、Nav2 栅格规划器及导航器已在当前工作区构建。`lio_backend/slam.launch.py` 在已有 MID360 输入下组合建图/定位后端与 2D 栅格转换节点。`real.launch.py nav_mode:=...` 仅启动导航，硬件必须已启动；地图模式通过 `NavigateToPose`/`goal_pose` 接收目标。尚未进行真机定位、规划和运动验证。

```bash
bash launch_real.sh robot_namespace:=robot_1
ros2 launch map_editor map_editor.launch.py robot_namespace:=robot_1

# 硬件启动后，可绕过前端直接启动导航（勿与 Operator 管理的导航并行）
ros2 launch robot_launch real.launch.py navigation_only:=true nav_mode:=lidar_mapping map_output_dir:=/maps/sessions
ros2 launch robot_launch real.launch.py navigation_only:=true nav_mode:=network_nav map_directory:=/maps/site_a map_source:=pcd
```

在新地图坐标系中执行给定矩形搜索（`coordinate_mode=1` 即 ENU）：

```bash
ros2 action send_goal /robot_1/area_search task_interfaces/action/AreaSearch \
  "{task_id: room_a, area: {coordinate_mode: 1, center_enu: {x: 10.0, y: 0.0, z: 0.0}, length_m: 10.0, width_m: 8.0, yaw_deg: 0.0}}"
```

使用旧图做增量建图时，需先向 `/<ns>/initialpose` 发布旧地图坐标系下的初始位姿；后端成功配准后才会建立 `map → odom`，区域搜索在定位 ready 前不会有有效 TF。
