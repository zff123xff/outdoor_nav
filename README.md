> **Current local navigation (TEB migration):** Go2-W uses TEB as the only controller. RPP/Theta* local repair and PathHysteresis have been retired. Global NavFn / Straight Planner remain. Global and local costmaps no longer load InflationLayer. See [TEB integration](docs/TEB_INTEGRATION.md) for dependency setup, topics, and validation. Historical RPP audit documents describe previous revisions only.

# outdoor_nav

Go2-W 的 ROS 2 Humble 导航工作区，支持独立仿真器与实机。任务入口、队列和四类基元执行器都由本仓库启动。

```text
MQTT robots/<namespace>/task ─→ mqtt_task_gateway ─┐
发送基元示例节点 ──────────────────────────────────┴→ /<namespace>/task (Task)
 → task_pipeline FIFO → PointGoal / MultiPoint / Patrol / AreaSearch Actions
 → GPS 转 ENU 目标点或区域探索路径 → Nav2 FollowPath → cmd_vel_nav → cmd_vel
```

## 构建与启动

```bash
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
bash build.sh
source install/local_setup.bash
# 独立启动仿真器，保持 ROS domain、命名空间、GPS 原点与本工作区一致
bash launch_sim.sh robot_namespace:=robot_1 use_mavros_bridge:=false
# 或连接实机（需 Go2-W SDK、MID360 和 MAVROS）
bash launch_real.sh robot_namespace:=robot_1
```

`use_mavros_bridge:=true` 时仿真入口可启动外部 UE 狗桥，默认仅启用 `dog`；导航工作区不启动仿真器。需要仿真时钟时传 `use_sim_time:=true`，并确认仿真器发布 `/clock`。不要同时启动仿真与实机导航入口。

开启 MQTT：增加 `mqtt:=true address:=tcp://<broker>:1883`；需要认证时传 `mqtt_username`、`mqtt_passwd`，无内置账号密码。消息是与 ROS Task 字段同构的 GPS JSON。状态回传 `robots/<namespace>/taskstatus`，任务事件回传 `robots/<namespace>/task_feedback`。

## 三种导航工作模式

系统按定位和地图来源提供三种 `nav_mode`。GPS 模式面向室外 GPS 导航；两种 LiDAR 模式均可用于室内或室外，不按场景拆分。

| 模式 | 定位与地图 | 任务到速度的主链路 |
|---|---|---|
| `gps_navigation` | PX4/MAVROS GPS 里程计 | GPS/点目标 → `straight_planner` → `controller_server` |
| `lidar_mapping` | MID360 点云 + IMU → FAST-LIO 里程计；lio_backend 新建地图或在旧 PCD 上增量更新 | ENU 矩形区域 → `SearchRegion` → co-search → `FollowPath` → `controller_server` |
| `network_nav` | PCD 定位使用 FAST-LIO + lio_backend/NDT；2D 栅格定位使用 FAST-LIO 里程计 + 点云转 LaserScan + map_server/AMCL | 目标点 → `net_navigator` → Nav2 栅格规划器或 PCT 多层规划器 → `FollowPath` → `controller_server` |

所有模式共用速度输出链：`controller_server → navigation_velocity_gate → twist_mux → Go2-W 驱动`。`network_nav` 不启动 `straight_planner`。同一时刻只运行一个导航模式。

### 推荐真机启动流程

`launch_real.sh` 默认只启动 Go2-W 和 MID360 硬件驱动。随后在同一 ROS domain 和命名空间启动 map_editor；在三个标签页选择模式、填写地图或任务参数，再启动导航或直接下发任务。停止导航会关闭编辑器启动的导航组件，硬件进程保持运行。

```bash
# 终端 1：只启动真机硬件驱动
bash launch_real.sh robot_namespace:=robot_1

# 终端 2：启动前端，source ROS 与本工作区
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
source install/local_setup.bash
ros2 launch map_editor map_editor.launch.py robot_namespace:=robot_1
```

### 各模式的运行流程

**GPS 导航**：启动 MAVROS/PX4 数据链、GPS 原点处理、`nav2_input_bridge`、`straight_planner` 和共用控制器。前端可下发地图系目标或 GPS 目标；GPS 目标先转换到导航地图系，再由 straight planner 生成路径交给 `controller_server`。现有点目标、巡逻、多点和区域搜索基元继续使用 GPS 导航链。

**LiDAR 建图与区域搜索**：启动 FAST-LIO 和 lio_backend。FAST-LIO 的退化诊断字段（`level`、`degen_cond_thresh`、`K_enter/K_exit`）**仅用于日志告警和诊断**，不参与融合权重；速度融合使用 `geometry_fusion` 的连续几何谱映射（`rho_low/rho_high/w_min`）。留空 `map_path` 时新建地图；提供旧 PCD 时需先输入该地图坐标系下的 `initialpose`，待后端配准后再增量更新。FAST-LIO 输出 `Odometry`，`nav2_input_bridge` 建立 `odom → base_link`，map-to-odom adapter 接入地图校正；SLAM 同时发布实时 2D 栅格。前端的矩形区域以 ENU/map 坐标提交，经 `SearchRegion` 转成 co-search 搜索区域，生成的 `FollowPath` 由共用控制器执行。建图结束后通过“保存建图成果”调用 `/robot_1/optimize_and_save_map`，保存新版本地图，不覆盖输入旧图。

**室内地图导航**：PCD 模式读取 `optimized_map.pcd` 或 `map.pcd`，优先使用同一 `map_directory` 中已有的 `map.yaml`/图像供 Nav2 全局代价地图和规划使用；没有栅格文件时，才从 PCD 的地面与障碍点生成临时栅格。自动转换会把未观察到的区域保持为 unknown；点云缺少足够地面证据时拒绝启动。PCD 与栅格须使用同一地图坐标系。PCD 定位需提供地图系初始位姿，FAST-LIO + NDT 配准发布 `map → odom` 校正。`map_source:=grid` 则用 map_server 和 AMCL 定位。目标经 `net_navigator` 转给全局规划器，再由 `controller_server` 利用实时点云局部代价地图执行避障。规划没有路网回退。

如已有 PCT 从同一 PCD 地图生成的多层层析地图，可加 `tomogram_path:=/data/maps/site_a/site_a_go2.pickle`。此时仍使用 PCD/NDT 定位，但全局规划直接读取 `.pickle` 的 `[5, 层, X, Y]` 可通行代价、地面高度和顶面高度网格，在相邻可通行层间搜索，不投影为单层 2D 地图。目标 `z` 为机器人底盘在地图系的高度，跨层目标应显式给出高度，并确认 PCD 与层析地图共用坐标系。局部避障仍使用二维滚动代价地图和实时点云；跨楼层实际行驶与重叠 XY 路径尚未经真机验证。

### 命令行直接启动

先通过硬件服务或 `bash launch_real.sh` 启动硬件。需要绕过前端时，停止 Operator 管理的导航任务后，可直接启动纯导航入口；不会启动任何硬件或 Foxglove。

```bash
# GPS 导航
ros2 launch robot_launch real.launch.py navigation_only:=true nav_mode:=gps_navigation robot_namespace:=robot_1

# 新建 LiDAR 地图，并设置输出目录
ros2 launch robot_launch real.launch.py navigation_only:=true nav_mode:=lidar_mapping robot_namespace:=robot_1 \
  map_output_dir:=/data/maps/sessions

# 基于旧图增量更新，输出仍写入新的地图版本目录
ros2 launch robot_launch real.launch.py navigation_only:=true nav_mode:=lidar_mapping robot_namespace:=robot_1 \
  map_path:=/data/maps/site_a/optimized_map.pcd map_output_dir:=/data/maps/sessions

# 室内地图导航；map_source 可用 auto、pcd 或 grid
ros2 launch robot_launch real.launch.py navigation_only:=true nav_mode:=network_nav robot_namespace:=robot_1 \
  map_directory:=/data/maps/site_a map_source:=pcd
# 已有 PCT 层析地图时，直接在多层栅格上全局规划
ros2 launch robot_launch real.launch.py navigation_only:=true nav_mode:=network_nav robot_namespace:=robot_1 \
  map_directory:=/data/maps/site_a map_source:=pcd tomogram_path:=site_a_go2.pickle
```

### 仿真运行

先启动 `outdoor_nav_sim` 中的传感器/执行器仿真，再用它的 ROS 环境启动 map_editor，并设置 `simulation_mode:=true` 和仿真 `nav.yaml`。不要再额外启动第二套导航栈。

```bash
source /home/nhy/Go2-w_nav/outdoor_nav_sim/ros_env.sh
source /home/nhy/outdoor_nav_1111/install/local_setup.bash
ros2 launch map_editor map_editor.launch.py robot_namespace:=robot_1 \
  simulation_mode:=true \
  navigation_params_file:=/home/nhy/Go2-w_nav/outdoor_nav_sim/simulation/config/nav.yaml
```

仿真传感器输入已完成 FAST-LIO 所需的雷达/IMU 时间戳对齐及 MID360 点云字段适配。启动 `lidar_mapping` 或 PCD 地图定位后，可检查 `/<ns>/Odometry` 和 `map → odom → base_link` TF 链确认定位输出正常。GPS 仿真导航链不依赖 FAST-LIO。

三种模式的组件详情、TF 所有权、地图保存规则和当前验证边界见[三种工作模式与 SLAM 能力](docs/REAL_NAV_MODES_CURRENT.md)。map_editor 前端使用说明见 [map_editor README](src/external_pkg/map_editor/README.md)。

## 四类任务示例

```bash
bash run_primitive.sh point_goal --check
bash run_primitive.sh point_goal
bash run_primitive.sh multi_point
bash run_primitive.sh patrol
bash run_primitive.sh area_search
```

示例配置位于 `src/external_pkg/task_pipeline/config/`；支持 `--file`、`--namespace`、`--dry-run`、`--check`、`--cancel`。GPS 配置可离线预览；ENU 示例在发送前向运行中的 `nav2_input_bridge` 查询唯一导航原点，再转换为 GPS。`--check` 仅检查 topic 订阅者，不提交任务。示例等待自身 `task_feedback` 终态；Ctrl+C 请求取消。巡线通过统一入口默认一次往返。

完整消息定义、进度语义、仿真/实机数据链路及验证命令见 [任务接口与数据链路](docs/TASK_PIPELINE.md)。

## 目录

- `src/robot_launch/`：两个系统启动入口、导航参数与 MAVROS GPS 频率配置。
- `src/external_pkg/task_interfaces/`：Task、SearchArea、TaskStatus、MultiPoint 和 AreaSearch。
- `src/external_pkg/task_pipeline/`：topic/MQTT 入口、FIFO 调度器和多点执行器；示例发送及其专用工具集中在 `task_pipeline/examples/`。
- `src/external_pkg/patrol_node/`：PointGoal、Patrol Action 执行器。
- `src/external_pkg/co_search/co_search_nav/`：完整移植的原生 co-search 建图、搜索、路径与 B 样条优化，以及 AreaSearch Action 适配。
- `src/external_pkg/multi_goal_to_gp_goal/`：保留供基元复用的坐标转换和导航 Action 客户端；旧 topic 执行器已移除。
- `src/navigation2/`、`src/driver/`：导航栈和硬件驱动。
- `tests/`、`deploy/`：回归验证与设备部署辅助。

相机检测为可选功能，见 [YOLO](src/yolo_detector/README.md)；硬件配置见 [驱动安装](docs/HARDWARE_DRIVERS_3RD.md)。

检测类别文件、区域搜索期间由 task_pipeline 管理的仿真目标节点及 ROS 接口见 [检测与仿真标记](docs/SIMULATION_TARGETS.md)。

### Go2-W 网卡不可用时的降级启动

硬件服务及 Operator 默认共享 `lo` 本机 DDS，并将 `GO2W_NET_IFACE` 作为可选 DDS 接口（CycloneDDS 0.10.x）。未配置、未插入、没有全局 IPv4 或链路未就绪时，硬件启动跳过 Go2-W 驱动，MID360、MAVROS、辅助 FAST-LIO、相机等仍按原有配置启动，Operator 仍可用于监控。已有导航启动条件不变（缺少 Go2-W 驱动时拒绝启动导航）。网卡恢复后，请在机器人停止运动及任务后重启硬件和 Operator，重新检测链路；不保证 DDS 在进程内自动重新绑定。手动 ROS CLI 同样应 source 工作区的 `setup_go2w.sh`（并加载正常 ROS/Unitree 环境），避免使用不一致的 DDS 接口。

`CYCLONEDDS_URI_OVERRIDE` 仍为高级部署选项，会完全覆盖默认 DDS 配置；自定义 XML 必须自行保证本机 DDS 连通及物理接口可选，否则可能重新引入网卡启动依赖。默认配置不会选用未配置的 Wi-Fi 或自组网接口。
