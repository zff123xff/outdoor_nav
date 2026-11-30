# Go2-W 真机三模式与新增基元实施方案（历史方案）

当前模式定义和 SLAM 能力以 [真机三种工作模式与 SLAM 能力](REAL_NAV_MODES_CURRENT.md) 为准。本文保留早期按“定点/室内探索/室外路网”划分的历史设计，后续实施不再按室内外拆分激光模式。

- 日期：2026-11-17
- 状态：设计草案；本轮只做静态阅读和方案编写，没有修改运行代码、编译、启动节点或发送运动任务。
- 目标入口：`launch_real.sh` → `robot_launch/real.launch.py`。
- 新增能力：室内未知空间自主探索、室外路网导航；保留现有定点导航。
- 室外交接依据：`/home/nhy/ww/docs/NET_SLAM_QUADRUPED_HANDOFF.md`。交接文档描述的是待移植源码，不是已经完成真机验证的产品。

## 1. 目标与设计决定

通过一个启动参数选择真机运行模式：

| 模式参数 | 中文名称 | 主要定位来源 | 规划方式 | 任务输入 |
|---|---|---|---|---|
| `nav_mode:=point_goal` | 定点导航，默认 | 当前 MAVROS/PX4 里程计 | 现有 straight_planner + 局部绕障 | 保留当前任务协议和基元 |
| `nav_mode:=indoor_explore` | 室内自主探索 | MID360 激光惯性定位建图 | co-search 前沿探索 | 新增 ExploreIndoor Action，无需中心和尺寸 |
| `nav_mode:=road_network` | 室外路网导航 | 已配准地图上的激光定位；后续支持已配准 MAVROS 定位 | 拓扑 A* + 路径切片 + 局部绕障 | 新增 NavigateRoadNetwork Action |

这里的模式决定启动哪些定位器、规划器和基元执行器；启动成功后进入待命，并不自动开始探索或前往目标。操作者仍通过 Action 或任务网关下发任务。

首版采用启动时选择，切换模式需要取消当前任务、确认停止，再退出并重启。暂不实现运行中热切换定位源和地图。

默认 `point_goal` 保持现有任务集合兼容，不能因增加模式而删除现有巡逻、多点、矩形区域搜索、巡检能力。新增模式只开放本模式可执行的任务，其他请求明确返回 `MODE_MISMATCH`。

新增模式不依赖真实 GPS 就能执行本地坐标任务；室外“路网导航”也不等于必须使用 GPS。只有以经纬度指定目标时才需要明确的地理配准。

## 2. 本轮阅读结果与现状限制

### 2.1 当前真机链路

`real.launch.py` 组合 Go2-W 驱动、MAVROS、odom relay、nav2、task pipeline、twist_mux、remote_override、GPS 原点设置。

- `nav2.py` 同时管理 MID360、静态 TF、input_bridge、controller、straight_planner 和生命周期。
- `pipeline.py` 默认创建 dispatcher、点目标/巡逻/多点、矩形搜索和目标巡检执行器。
- `straight_planner` 已提供 `navigate_to_pose`，controller 提供 `follow_path`。
- controller 输出重映射为 `cmd_vel_nav`，经 twist_mux 输出 `cmd_vel`，Go2-W 驱动发送 `/api/sport/request`。
- `/api/sport/request` 和 `/lf/sportmodestate` 是底层固定接口；上层 namespace 不构成多个实体机器人共享同一底层 DDS 网络的隔离机制。

### 2.2 室内探索的缺口

源码：`co_search_nav/co_search_nav/executor.py`、`configuration.py`、`src/search_engine.cpp`，以及 `upstream/plan_env/src/sdf_map.cpp`。

- 已有前沿规划和 `co_search` 策略，但当前 YAML 默认是 `parallel_lines`。
- 当前 AreaSearch Action 中心是 NavSatFix，入口要求 origin 存在，内部强制按 GPS 任务处理。
- ENU 示例发送器先取导航参考原点，再把 ENU 转成经纬度。因此现有 ENU 示例不代表公开 Action 已支持纯局部探索。
- `configuration.py` 按矩形长宽生成地图尺寸、搜索盒子、任务中心和方向。
- SDF 地图按初始尺寸分配多个密集体素数组；不能靠动态修改一个参数就扩容。
- 当前覆盖率和部分完成逻辑基于有限矩形，不能直接作为未知建筑探索完成条件。

### 2.3 室外移植的缺口

源项目：`/home/nhy/ww/nav/src`。

- `nav2_net_planner` 提供独立 ComputePathToPose action server；不是本项目现有 straight_planner 的简单参数模式。
- `nav2_net_system` 提供 net_navigator，其 NavigateToPose 会与当前 straight_planner 冲突，必须互斥启动。
- 源 SLAM `laser_slam_3d` 消费 Livox CustomMsg 和 IMU，当前真机雷达默认输出 PointCloud2。
- 源 input_bridge 耦合 GPS 握手、点云转换和 odom TF；不整体替换目标工程的 input_bridge。
- 源 launch 启动 Scout CAN 底盘，绝不能整套照搬。
- 已抽查源 SLAM 的 odom 发布包含基座速度和角速度，移植仍需核对外参方向、frame、时间和协方差，不能仅依据字段存在判定正确。
- 源工程含同名 Nav2 fork 和自定义日志消息，直接复制整套 navigation2 会产生 ABI、插件和行为覆盖风险。

### 2.4 已知远端部署前置问题

此前对 `nhy@192.168.56.1` 的只读检查发现：ROS 辅助脚本和 `~/ww/3rd/setup.bash` 缺失、当前 Go2-W 安装产物不完整、部分 install 链接指向 `outdoor_nav_1105`。这些是此前检查记录，不是本轮重新验证的实时状态。

实施前应在当前源码目录重新生成 build/install，统一系统 ROS 和独立硬件依赖入口。不得把旧 build/install 复制到新目录，或为了新增模式再次叠加旧导航工作区。

## 3. 启动参数与用户操作

以下是拟实现接口，当前版本尚不可执行。

```bash
# 兼容现有默认行为：加载定点导航及现有基元，等待任务
bash launch_real.sh nav_mode:=point_goal robot_namespace:=robot_1

# 室内：从当前位置建立局部地图，等待自主探索任务；不要求 GPS
bash launch_real.sh nav_mode:=indoor_explore robot_namespace:=robot_1 \
  exploration_config:=/home/nhy/maps/config/indoor_explore.yaml \
  map_output_dir:=/home/nhy/maps/session_001

# 室外：加载已完成配准的地图包，等待路网导航任务
bash launch_real.sh nav_mode:=road_network robot_namespace:=robot_1 \
  map_directory:=/home/nhy/maps/site_a
```

### 3.1 参数契约

| 参数 | 设计默认值/作用 | 验证规则 |
|---|---|---|
| `nav_mode` | `point_goal` | 仅允许三个枚举；错误值在创建硬件节点前退出 |
| `robot_namespace` | `robot_1` | 统一规范为不带首尾 `/` 的合法非空 namespace |
| `localization_source` | `auto` | point→mavros；indoor→lio_mapping；road→lio_localization |
| `params_file` | 按模式选 YAML | 保留旧参数名；模式配置具有完整必要字段 |
| `lidar_config_file` | 部署配置的 MID360 JSON | 检查文件、网络地址格式；不硬编码开发机路径 |
| `lio_config_file` | 机器狗 LIO 参数 | 普通算法 YAML，区别于 ROS 节点参数 YAML |
| `exploration_config` | 室内探索默认配置 | 限制时间/距离/内存、前沿策略等 |
| `map_directory` | 无 | road 必填；不能默认加载源项目样例地图 |
| `map_output_dir` | 无 | indoor 必填；新会话目录，已有地图不隐式覆盖 |
| `use_mid360` | true | false 表示使用外部雷达输入，仍须实际数据就绪 |
| `use_go2w_driver` | true | 延续现有开关 |
| `use_mavros` | 按定位源决定 | indoor 默认 false；road LIO 默认 false；可单独开作遥测 |
| `use_auto_origin` | 按模式决定 | 仅 point+mavros 默认开启；新 LIO 模式关闭 |
| `mqtt` | false | 开启任务网关，不自动开始任务 |
| `use_foxglove` | true | 延续现有可视化开关 |

首版禁止 indoor 选择 mavros-only；road 选择 MAVROS 必须另行完成 map↔ENU 配准能力验收后开放。显式冲突参数应报错，不能默默忽略。

所有预检查仅检查依赖和配置；真实通信、定位状态由运行时 readiness 检查。文件存在不代表设备已连接。

### 3.2 配置组织

拟新增：`point_goal.yaml`、`indoor_explore.yaml`、`road_network.yaml` 和 `go2w_lio.yaml`。公共机身尺寸、雷达外参和速度约束集中到公共配置；生成每个模式完整有效配置后再执行 namespace 重写。

沿用 `params_file` 覆盖机制；禁止以多个 YAML 不透明覆盖同一参数。保存最终解析配置与模式摘要供排错。

## 4. 启动架构与接口所有权

拆分 `nav2.py` 的传感器、定位、控制和规划职责，避免切换规划器时重复启动硬件。

```text
real.launch.py：解析模式、检查配置、选择组件
 ├─ common_hardware：Go2-W、单份 MID360、遥控、twist_mux
 ├─ localization：MAVROS 或 LIO，唯一 odom/TF 权威
 ├─ controller：单个 controller_server + local_costmap
 ├─ mode_planning
 │   ├─ point_goal：straight_planner
 │   ├─ indoor_explore：indoor executor + co-search engine
 │   └─ road_network：road executor + net_navigator + net_planner
 └─ task ingress / readiness / lifecycle / diagnostics
```

| 接口 | point_goal | indoor_explore | road_network |
|---|---|---|---|
| `navigate_to_pose` | straight_planner | 首版不提供，防止旁路导航 | net_navigator |
| `compute_path_to_pose` | 不新增 | 不使用路网规划器 | net_planner |
| `follow_path` | 唯一 controller | 同一控制器实现 | 同一控制器实现 |
| `explore_indoor` | 不启动 | ExploreIndoor executor | 不启动 |
| `navigate_road_network` | 不启动 | 不启动 | Road executor |
| `/robot_1/odom` | MAVROS relay | LIO 适配层 | LIO 适配层 |

任务 Action 是外部入口；底层 NavigateToPose/FollowPath 是内部执行接口。编辑器、MQTT、ROS 示例都经同一个任务准入/互斥协调器。不能只有 dispatcher 忙碌检查，而让直接 Action 或 `/goal_pose` 绕过互斥。

旧 `/goal_pose` 在 point 模式保留，但纳入协调；road 模式将编辑器目标转换为 road 任务；indoor 模式明确拒绝目标话题导航。所有执行器持有任务令牌，取消完成前不释放。

新模式无任务时不输出非零导航速度。Go2-W 当前启动后会发 BalanceStand，应在帮助和部署说明中保留此事实；“不自动执行导航任务”不等于驱动完全无硬件动作。

## 5. 新增基元与协议兼容

### 5.1 ExploreIndoor.action 草案

```text
# Goal：不包含经纬度、区域中心和宽高
string request_id
float64 max_duration_s
float64 max_travel_distance_m
float64 max_radius_m
bool save_map_on_finish
---
# Result
bool success
string outcome
string message
string map_session_id
string map_manifest_path
float64 observed_free_area_m2
float64 traveled_distance_m
---
# Feedback
string phase
float64 elapsed_s
float64 observed_free_area_m2
uint32 reachable_frontiers
float64 traveled_distance_m
```

限制为正数；Goal 的零值表示使用部署配置，最终必须得到有限有效值。任务只可收紧部署上限，不能放宽。未知面积没有可信百分比分母，不伪造探索进度百分比。

### 5.2 NavigateRoadNetwork.action 草案

```text
# Goal
string request_id
string map_id
string map_version
uint8 target_type  # MAP_POSE / NODE_ID / GPS，拟定义对应常量
geometry_msgs/PoseStamped target_pose
int64 target_node_id
sensor_msgs/NavSatFix target_gps
bool allow_goal_snap
float64 max_snap_distance_m
---
# Result
bool success
string outcome
string message
geometry_msgs/PoseStamped reached_pose
geometry_msgs/PoseStamped resolved_goal
float64 snap_distance_m
---
# Feedback
string phase
float64 route_remaining_m
float64 traveled_distance_m
int64 current_edge_id
```

按 target_type 只接受一个有效目标；map_id/version 必须匹配已加载地图。首版实现 MAP_POSE 和 NODE_ID；GPS 仅在地理配准完成后启用，未支持时明确返回错误。

默认不允许将远离路网的目标静默替换为吸附点。允许吸附时，反馈和结果必须公开 resolved_goal；不允许吸附时需验证到精确目标的末段连接，无法验证则拒绝。

### 5.3 公共消息与 MQTT

保留现有 `Task.msg`、140/141/142/143/145 的字段及语义；不把 `center`、`air_route`、`gait_speed` 重新解释为新任务参数。现有坐标为 float32，经纬度精度有限，新接口使用 PoseStamped/NavSatFix 的 double。

新增独立的版本化 `TaskCommandV2.msg` 和 `TaskStatusV2.msg`，话题为 `/robot_1/task_v2` 和 `/robot_1/task_status_v2`；消息字段及校验契约见 [TASK_V2_INTERFACE.md](TASK_V2_INTERFACE.md)。接口消息已定义，运行时接入仍待实现：

- command：schema_version、request_id、kind、cancel，以及两个强类型 payload；只允许所选 kind 的 payload 生效。
- status：request_id、mode、kind、phase、outcome、message 和指标；支持无百分比的探索反馈。
- 两种协议共用协调器、同一任务所有权，不能并行驱动机器人。
- MQTT 新入口建议 `robots/robot_1/task_v2`，旧 `robots/robot_1/task` 保持兼容。
- 新 kind 使用 `indoor_explore`、`road_network`，暂不占用未确认的数字任务 ID；若上位机必须使用数字 ID，单独登记映射后再实现。
- QoS 1 重发通过 request_id 去重；拒绝 retained 运动任务。取消按 request_id 精确匹配；网关优先处理取消，不被普通待发任务阻塞。
- 首阶段直接 ROS Action 可验收两个基元，第二阶段补齐 V2 ROS/MQTT 入口；完整交付包含两者。

## 6. 室内自主探索实施设计

### 6.1 定位和数据输入

从源工程迁移 `laser_slam_3d`，室内使用不加载旧图的新建图会话。启动位置建立局部世界坐标，方向由初始化定义，不声称局部 x 天然指东。

输入为 MID360 点云和雷达 IMU，不依赖 MAVROS IMU 单独推算位置。IMU 初始化、匹配质量、时间戳及位姿新鲜度都通过后才进入 READY。

### 6.2 地图扩展：明确区分过渡版本和完整版本

过渡版本可在部署配置中预留一个有限地图上限，由启动位姿生成初始探索盒子；用户无需输入建筑中心/尺寸，但触及边界只能报告 `BOUNDARY_REACHED`。这只是验证前沿探索链路，不算完整的未知范围探索交付。

完整版本选择“有限预算内按需扩大密集地图”的第一阶段实现，暂不把全部 co-search 上游改成分块稀疏地图：

1. 初始范围以启动位置为中心，尺寸来自系统配置，不来自用户对建筑大小的估计。
2. 可达自由空间或前沿接近存储边界时触发扩容检查，不能将数组外部当作已探索/障碍导致假完成。
3. 暂停路径派发并取消当前 FollowPath；确认控制停止后进入 `EXPANDING_MAP`。
4. 获取地图写锁，缓存有界的传感器输入；检查新尺寸体素数与峰值内存预算。
5. 分配新缓存，用世界坐标映射搬移占用状态；保持未知、自由、占用三态，新区域为未知。
6. 重建膨胀、ESDF、射线统计缓存和索引；前沿、分区、SNN、路径缓存重新计算，不能复用旧体素地址。
7. 保持探索世界坐标不变，发布新 map revision，再恢复输入与规划。
8. 不因扩容清空累计已探索区域、黑名单和路径历史。保留的世界坐标记录重新映射。

扩容必须审计所有持有 map origin、voxel index、体素指针的模块。粗略内存按体素总数乘每体素所有数组开销估计，另外计入旧新缓存同时存在、SLAM 和 Nav2 的内存峰值；不只统计 occupancy 数组。

达到配置的内存/半径/时间上限时停止并返回 PARTIAL 类结果，不能宣称已探索全部建筑。分块地图可作为后续大场景优化，不作为一句“自动扩展”掩盖的既有能力。

### 6.3 探索策略与结束判定

- 使用 `search_strategy: co_search`；复用前沿候选、可达性、路径规划和局部控制。
- 从当前位置开始，不再执行“进入指定矩形”阶段。
- 首版范围为单层、可平面通行空间，不自动上下楼/乘电梯。
- 无前沿只在定位、传感器、地图更新均正常且地图边界不截断探索时，经过多个规划周期和最小持续时间确认。
- 规划失败或前沿暂时被动态障碍阻挡，不等于没有前沿；分别记录 UNREACHABLE/RETRYING。
- 完成语义为“在当前会话与感知约束下没有剩余可达前沿”，不代表关门后的空间已搜索。
- 首版结束后原地停止并保存地图；自动回到起点不在首版范围。

状态：`WAITING_LOCALIZATION → INITIALIZING_MAP → EXPLORING ↔ EXPANDING_MAP/RECOVERING → STOPPING → SAVING → TERMINAL`。

| outcome | Action 终态 | 含义 |
|---|---|---|
| `EXPLORATION_EXHAUSTED` | SUCCEEDED | 稳定确认无可达前沿 |
| `TIME_LIMIT` / `DISTANCE_LIMIT` / `MEMORY_LIMIT` / `BOUNDARY_REACHED` | ABORTED，success=false | 部分探索结果已保存，不宣称完成 |
| `LOCALIZATION_LOST` / `SENSOR_STALE` / `PLANNING_STALLED` | ABORTED | 停止后说明原因 |
| `CANCELED` | CANCELED | 用户取消；保存行为由配置决定 |
| `MAP_SAVE_FAILED` | ABORTED | 要求保存但失败；保留探索指标和原始原因 |

地图保存写入会话临时目录，完成校验后原子生成 manifest；不得覆写源地图。源 save/load 服务的路径解释需要适配，不能照用标准二维 map_server 语义。

## 7. 室外路网导航实施设计

### 7.1 移植边界

| 源模块 | 处理方式 |
|---|---|
| `nav2_net_planner` | 迁移解析与独立 action server；修复图算法边界 |
| `nav2_net_system` | 迁移导航状态机、滚动切片；改为相对接口并纳入任务令牌 |
| `laser_slam_3d` | 完整保留其构建依赖和许可证，封装机器狗定位接口 |
| `nav2_a_star_rpp` | 首版不整包替换；先复用目标工程已有 Theta*/RPP 控制器 |
| 源 controller/costmap/Nav2 基础包 | 逐项对比必要差异，不覆盖目标同名包 |
| 源 input_bridge | 只提取需要的点云转换和投影算法，不移植 GPS 握手绑定位姿的结构 |
| `map_editor` | 后续独立桌面工具阶段；修改目标发送与地图协议 |
| Scout/CAN 驱动 | 不迁移、不启动 |

复用当前控制器会与源 A-star RPP 存在行为差异；必须验证 supplied path 保留、局部绕障和切片更新。若不满足，再选择性迁移所需逻辑，而不是叠加两套 FollowPath server。

### 7.2 路网与地图包

建议目录：

```text
site_a/
  manifest.yaml       # 格式版本、map_id、版本/hash、坐标系、适用机型
  net.yaml            # 源自定义段式文本，不能用普通 YAML parser 解析
  localization/       # map.pcd、源定位实际需要的元数据
  occupancy/          # 可选二维底图
  georeference.yaml   # 可选；投影、地理原点、地图与 ENU 配准
```

地图包读取路径与会话保存路径分离；默认只读。源 SLAM 的 `load_map_path` 同时影响保存位置，需要在适配时拆分，避免污染交付地图。

载入时校验空图、重复 ID、悬空边、有限坐标、单向边、虚拟节点保留 ID、版本和坐标一致性。首版单地图单层；遇到楼梯/电梯等未实现执行能力的类型，拒绝相关路线，不能仅因图上连通就执行。

`obt` 当前没有禁边语义，编辑器掩膜也没有自动进入 costmap。首版不将其宣称为禁行能力；可执行禁行规则必须有显式解析、规划和控制侧消费链。

### 7.3 必须先修复的路网问题

1. 同一边内两个虚拟吸附点的直接连接，分别验证双向、单向正向/逆向。
2. A* 使用不可变队列项；改善代价时重新入堆，跳过过期项。
3. 图解析失败返回明确原因，不继续用半有效图。
4. 起点接入和终点脱离路网的连接段必须检查；源 15 m 吸附阈值不直接继承为机器狗默认值。
5. 单点路径、重复点、空路径和终点经过后裁剪，消除 `.back()` 空访问。
6. 所有外层 Action 在规划失败、控制失败、取消、超时都进入正确终态。
7. 切片请求加 generation/sequence；旧结果不能覆盖新路径或结束新任务。
8. 不宣称未接线的 freeze 参数有效；首版采用切片变化阈值/更新节流并验证控制连续性，确需冻结再补完整双向协议。

### 7.4 到达与失败语义

只有机器人实际位姿满足 resolved_goal 的位置/朝向要求、最后一个 FollowPath 成功且速度停止条件满足，才报告 ARRIVED。不能只凭剩余路径变空或切片执行成功。

道路封死时，局部绕障只能在允许通行区域内进行。首版若没有可靠的封边检测和全局重规划协议，返回 `ROUTE_BLOCKED`；后续通过任务内临时封边表重规划，不能假设 `obt` 已实现此功能。

路网模式要求已有地图与路网。室内探索生成的点云地图不会自动变成可导航的拓扑路网，生成/编辑/配准仍是单独步骤。

## 8. 统一传感器、定位与 TF 契约

### 8.1 点云类型分离

LIO 模式只启动一个雷达驱动，输出 CustomMsg 到 `/robot_1/livox/lidar_raw`，IMU 到 `/robot_1/livox/imu`。独立 `lidar_cloud_adapter` 转换出 PointCloud2 到 `/robot_1/livox/lidar`，供现有 costmap/co-search 使用。

定点 MAVROS 模式可保持现有原生 PointCloud2 输出。禁止同一话题同时出现 CustomMsg 和 PointCloud2，禁止为两种消息启动两份连接同一 MID360 的驱动。

转换层保留真实采样时间、frame、强度等必要字段。原始转换不是去畸变；后续接 LIO 去畸变云时需另行确认坐标系和时间语义。导航输入经过明确的自体过滤和机身相对高度处理，不能套用 Scout 安装外参。

### 8.2 TF 所有权

| 模式 | map→odom | odom→base_link | base_link→livox_frame |
|---|---|---|---|
| point + MAVROS | 当前固定关系，需原点一致 | input_bridge | 公共静态外参发布器 |
| indoor LIO 首版 | 单位静态变换 | LIO 唯一发布 | 公共静态外参发布器 |
| road LIO 首版 | 单位静态变换，map 与定位世界同义 | LIO 唯一发布 | 公共静态外参发布器 |

LIO 首版沿用源的实际 frame 结构，禁止 input_bridge 再发布同一 TF，也不启动 MAVROS odom relay。全部 frame 显式加 namespace，TF 话题仍使用标准 `/tf`、`/tf_static`。

该首版结构不承诺全局重定位/回环跳变时 odom 连续。发生位姿重置时立即停止任务、更新 map epoch、使旧路径和探索地图失效；完成一致性恢复后由操作者重新下发。若要求回环过程中连续导航，必须进一步提供连续 odom 和独立 map→odom 校正，并重建已积累地图，不能只修改 `use_odom_tf`。

odom 使用 `header.frame_id=robot_1/odom`、`child_frame_id=robot_1/base_link`，pose 与 TF 一致，twist 在 child frame 表达。修复现有 relay 写裸 `odom` 的问题，尤其 co-search adapter 会读取该 frame。

源 LIO 外参矩阵与静态 TF 必须来自同一份机器狗外参，检查变换方向及逆矩阵。保持三维定位；2D规划的投影规则显式定义。首版使用现有 base_link 约定，不额外引入未验收的 base_footprint。

### 8.3 GPS 与地图配准

新 LIO 模式不启动 auto_set_gp_origin，也不伪造 GPS 来绕过 origin 门槛。室内 ExploreIndoor 入口完全移除 GPS 参数依赖。

road GPS 目标采用独立转换器：统一与当前工程的坐标实现，读取地理原点和 map↔ENU 刚体变换；明确高度基准。源编辑器的局部线性投影、源 bridge 的球面投影不能混用。

本地目标不等待 FCU 原点握手。配置地理原点不等于获得地理配准，未配准时拒绝 GPS 目标；首版地图本地坐标目标可以先完成全链路。

## 9. 就绪、取消、失联与速度控制

拟新增统一 readiness 状态，至少包含：定位是否初始化/健康、odom/TF 是否新鲜、点云是否新鲜、控制器是否 active、必需 Action 是否 ready、地图/路网是否校验通过。LIO 状态 Int32 的枚举从源实现核实并映射，不能直接当 Bool。

- 启动阶段等待上述条件，超时报告具体缺项；不以生命周期 active 替代真实定位就绪。
- 任务运行中定位或传感器失效：取消下层 action、阻断导航速度、报告终态；不自动切换到另一个坐标系定位源。
- 取消采用 STOPPING 阶段：等待下层取消结果和速度停止证据，之后释放任务令牌。
- 增加受 readiness 控制的导航速度门控：controller 输出 `cmd_vel_nav_raw`，门控输出 `cmd_vel_nav`，再进现有 twist_mux。watchdog 失效时输出零并停止转发；节点退出时依赖驱动命令超时兜底。
- 遥控保持现有优先级；遥控接管时暂停/取消导航，释放遥控后默认不自动恢复旧任务。导航停止保证的是导航输出，不能谎称可以阻止操作者仍在发送的遥控运动。
- 保留驱动限速和超时停止，不绕过碰撞检查。导航 profile 的速度上限应与驱动一致。
- 仅检查安装/通信时不启动带 BalanceStand 的驱动，不发送导航目标。

## 10. 文件级改造清单

以下路径为拟新增/修改，均相对当前仓库；包名可在实现前按构建依赖闭包微调。

| 文件/目录 | 工作 |
|---|---|
| `launch_real.sh` | 帮助、模式参数透传、环境错误提示、准确打印最终 namespace/mode |
| `setup_go2w.sh`、`setup_hardware.sh` | 可移植 ROS 环境入口、明确独立硬件安装路径 |
| `src/robot_launch/launch/real.launch.py` | 模式选择、参数组合预检查、组件互斥 |
| `src/robot_launch/robot_launch/bringup/` | 拆出 hardware/localization/controller；新增 indoor/road 组件 |
| `src/robot_launch/config/` | 三模式参数、LIO 外参、readiness 配置 |
| `src/external_pkg/task_interfaces/` | 两个 action、V2 command/status，更新 CMake/package 依赖 |
| `src/external_pkg/task_pipeline/` | 模式准入、任务所有权、V2 网关、两个执行器与示例 |
| `src/external_pkg/co_search/co_search_nav/` | 新探索入口、无矩形完成语义、地图扩展协调 |
| `src/external_pkg/co_search/upstream/plan_env/` 等 | 体素扩容及依赖索引/前沿重建；保留矩形模式回归 |
| `src/localization/laser_slam_3d/`（新增） | 有选择地迁移源包并完整保留必要内部依赖 |
| `src/navigation2/nav2_net_planner/`（新增） | 路网解析、图搜索、ComputePathToPose |
| `src/navigation2/nav2_net_system/`（新增） | net_navigator、action/切片生命周期修复 |
| `src/external_pkg/lidar_cloud_adapter/`（新增） | 纯点云转换、自体过滤，不依赖 GPS |
| 定位适配/readiness/速度门控模块（新增） | 统一状态、frame、就绪检查和导航命令控制 |
| `build.sh`、部署脚本 | 明确真机构建包含 go2w_driver；按新依赖闭包构建 |
| `docs/`、`tests/`、各包 `test/` | 协议、部署、用户操作与回归验收 |

源日志对 `nav2_msgs/Log`、`nav2_common/status.hpp` 的依赖优先改成目标工程的日志与明确内部状态枚举，不为兼容日志整包覆盖 nav2_msgs。源 `ENABLE_ROBOT_MSG` 等可选模块按实际依赖审计，未用功能关闭。

## 11. 分阶段实施与交付门槛

### P0：部署与接口基线

修复环境路径、旧 install 链接、Go2-W 构建遗漏；记录源码版本、包前缀、消息和插件来源。交付当前 point 模式可重复构建与依赖清单，尚不启动运动验收。

### P1：三模式启动骨架与任务协议

完成 launch 分层、参数校验、模式能力表、两个 Action 和共享任务协调；模式缺模块时报错，不以空壳节点假成功。保证默认 point 模式接口兼容。

### P2：雷达与 LIO 公共定位

完成 CustomMsg/PointCloud2 分离、外参统一、namespace、odom/TF 权威、readiness 和导航速度门控。先验证定位与地图加载保存，再接运动。

### P3：室内自主探索

先做有限预算地图的前沿链路验证，再完成动态扩容、正确结束语义和保存；扩容未完成时明确标注“有限边界试验版”，不能验收成完整自主探索。

### P4：室外路网导航

先迁移图规划并修复算法边界，再接 net_navigator 和现有控制器；完成本地目标、node id、到达/取消/阻塞结果。LIO 地图重定位失败时不能接受运动任务。

### P5：统一任务入口与工具

完成 V2 ROS/MQTT 网关、命令示例、错误码；接地图编辑器的只读预览、实际 Action 状态与取消。GPS 目标及配准作为明确的增量验收项，不阻塞本地路网目标先行交付。

### P6：NX 集成验收

验证内存/CPU/时延、地图扩容峰值、雷达丢帧、长时间漂移与遥控接管。记录软件/配置/地图版本、任务请求、最终位姿和终态；形成交付操作手册。

## 12. 验收矩阵（后续实施时执行，本轮未执行）

| 类别 | 场景 | 通过标准 |
|---|---|---|
| 启动 | 默认/三个模式/非法组合 | 默认兼容；单雷达、单控制器、TF 与 action 无重复；错误组合启动前拒绝 |
| 依赖 | ARM64干净构建、旧工作区未 source | 所有包/插件来自预期前缀，不依赖旧 build/install |
| 任务协议 | 旧任务、新 Action、V2、重复 MQTT | 无破坏旧协议；模式不符拒绝；重发不重复运动 |
| 所有权 | 两客户端竞争、取消期间新任务、旧回调返回 | 始终一个任务驱动控制；旧结果不串入新任务 |
| 室内无 GPS | 无 FCU/无 GPS，LIO 正常 | 可进入 READY 并执行探索，不等待经纬原点 |
| 地图扩容 | 四边/角点扩容、连续多次扩容 | 世界坐标不变，已知状态保留，前沿和 ESDF 正确，无失效索引 |
| 资源 | 内存上限/扩容峰值/输入积压 | 有界资源，明确部分结果并停止，无 OOM 假完成 |
| 探索完成 | 多房间、死胡同、关门、动态堵塞 | 无前沿稳定确认；不可达/遮挡/数组边界不误报全覆盖 |
| 路网算法 | 单向、同边、断图、非法图、远目标 | 正确路由或明确失败，最短路与参考算法一致 |
| 路网跟踪 | 切片更新、单点/空路由、取消/超时 | 无崩溃和旧回调串任务；正确终态及实际停止 |
| 到达语义 | 目标吸附/精确目标/朝向 | 不把吸附点当原目标到达，反馈实际 resolved_goal |
| 定位故障 | 初始化失败、旧 last_pose、TF 过期、位姿跳变 | 禁止新任务，执行中停止，恢复需明确重建/重下发 |
| 点云 | 类型、QoS、时间、外参、自体和低障碍 | 消费真实点云；地面/自体不持续误标，低障碍可检测 |
| 机器狗 | 速度轴/单位、限速、遥控抢占、命令断流 | 输出和实际运动一致，取消/失联停止可靠 |
| 地图工具 | 读写版本、只读载入、保存失败 | 地图不被覆盖，版本一致；界面显示真实 Action 状态 |
| 地理配准 | ENU旋转/平移、高程、原点不一致 | 转换误差符合场地验收要求；未配准拒绝 GPS 目标 |

顺序为纯逻辑检查 → 离线数据/回放 → 隔离仿真（模拟器仍属于 sim_ws）→ 真机静态传感器 → 有限场地运动。自动集成测试使用隔离域并清理进程；真机检查保留实际 DDS 配置，不把测试域强加到机器人。

当前障碍高度配置含 0.8 m 下限，不直接沿用为室内安全配置。必须按机器狗身高、桌椅腿、低矮障碍、地面起伏重新标定；2D避障不提供负障碍检测或落足规划。

## 13. 首版范围和待确认事项

本方案默认：单机器人、单层平面通行；新模式采用雷达自身 IMU 的 LIO；模式切换需要重启；启动后等待任务；探索结束原地停止；室外先支持本地坐标和节点目标；复用现有控制器。

以下事项在对应阶段实施前确认，不阻塞本轮方案交付：

1. 室外正式地图/路网目录、地理配准资料和地图版本责任人。
2. 室内探索时间、最大半径、NX 内存预算及地图保存位置。
3. 上位机是否接受新增 V2 入口，或必须登记新的数字任务 ID。
4. 是否要求室内跨楼层、自动返航、回环期间连续导航；这些会扩大首版范围。
5. 是否将 Qt 地图编辑器一起部署，还是只使用其产出的路网文件。

完成标准：三种模式能通过同一入口选择；两个新基元有可观测的任务生命周期、定位健康约束和真实停止/到达验证；既有定点与任务接口保持兼容。安装成功、节点启动、路径生成或命令发布均不单独构成任务完成。
