# 真机三模式任务话题契约

## 入口与兼容性

| 启动模式 | 命令话题 / 类型 | 允许的任务 | 状态话题 / 类型 |
|---|---|---|---|
| `gps_navigation` | `/<ns>/task` / `task_interfaces/msg/Task` | 旧协议 `140/141/142/143/145` | `/<ns>/robot_task_status` / `task_interfaces/msg/TaskStatus`；事件为 `/<ns>/task_feedback` |
| `lidar_mapping` | `/<ns>/task_v2` / `task_interfaces/msg/TaskCommandV2` | 可选 `kind=indoor_explore` 前沿探索；手动建图通过后端地图服务保存 | `/<ns>/task_status_v2` / `task_interfaces/msg/TaskStatusV2` |
| `network_nav` | `/<ns>/task_v2` / `task_interfaces/msg/TaskCommandV2` | `kind=road_network` | `/<ns>/task_status_v2` / `task_interfaces/msg/TaskStatusV2` |

`<ns>` 与 `launch_real.sh robot_namespace:=...` 相同。旧 `Task.msg` 的字段和任务 ID 不改；V2 不占用新的数字任务 ID，也不把旧字段重解释成探索或路网参数。一个 ROS 话题只有一种消息类型，因此新任务使用独立的 `/task_v2`。当前仓库仅定义 V2 消息；新模式的订阅、Action 转发、状态发布和 MQTT 网关仍待实现。

## `TaskCommandV2` 命令

- `schema_version` 必须为 `2`。未知版本拒绝并发布 `rejected` 状态。
- `request_id` 是非空、由请求方生成的唯一标识。相同 ID 与相同内容的重发不得重复启动任务；相同 ID 携带不同内容必须拒绝。
- `kind` 只能是 `indoor_explore` 或 `road_network`；`indoor_explore` 仅属于 `lidar_mapping` 模式，`road_network` 仅属于 `network_nav` 模式。否则返回 `MODE_MISMATCH`。任务 kind 是现有消息字段名，不限制使用场景为室内或室外。
- `cancel=false` 时只填写与 `kind` 对应的强类型 payload；另一 payload 保持 ROS 默认值。
- `cancel=true` 时只需 `schema_version`、`request_id`、`kind`、`cancel`；两份 payload 均保持默认值。只能取消同 ID 的任务，不能取消其他任务或充当全局停止。
- 同一机器人一次只允许一个运动任务。任务所有权从接受起保持到控制已停止、取消/失败收尾完毕；直接 Action 和其他入口也须使用同一协调器。

### 室内探索 payload：`ExploreIndoorTask`

不包含 GPS、区域中心或宽高；从当前定位起点开始探索。`max_duration_s`、`max_travel_distance_m`、`max_radius_m` 均以 `0` 表示使用部署默认值，非零值须为有限正数且只能收紧部署上限。最终解析后的限制必须有限且为正。`save_map_on_finish` 指定任务结束时是否尝试保存地图；保存失败应报告明确失败结果。

### 室外路网 payload：`RoadNetworkTask`

`map_id`、`map_version` 必须与已加载地图包一致。`target_type` 只能选一个目标：

| `target_type` | 有效字段 | 要求 |
|---|---|---|
| `MAP_POSE=1` | `target_pose` | `header.frame_id` 为已加载地图坐标系；位姿有限、四元数有效 |
| `NODE_ID=2` | `target_node_id` | 节点 ID 存在于已加载路网 |
| `GPS=3` | `target_gps` | 仅在地图地理配准完成后开放；首版未实现时明确拒绝 |

未选中的目标字段保持默认值。`allow_goal_snap=false` 时 `max_snap_distance_m` 为 `0`；允许吸附时距离须为有限正数，且不得超过部署上限。执行结果须公开实际采用的 `resolved_goal` 和 `snap_distance_m`；若不允许吸附，必须验证目标点的可执行连接段。

## `TaskStatusV2` 状态

每条状态包含 `schema_version=2`、`request_id`、当前 `mode`、提交的 `kind`、`phase`、`outcome` 和可读的 `message`。`phase` 取消息中定义的 `accepted`、`executing`、`canceling`、`finished` 或 `rejected`；`finished`/`rejected` 是终态，每个请求最终只发布一次终态。非终态的 `outcome` 为空；终态填稳定的机器码，例如室内的 `EXPLORATION_EXHAUSTED`、`TIME_LIMIT`、`MAP_SAVE_FAILED`，路网的 `ARRIVED`、`ROUTE_BLOCKED`，以及公共的 `CANCELED`、`MODE_MISMATCH`、`LOCALIZATION_NOT_READY`、`MAP_MISMATCH`、`FAILED`。失败原因放在 `message`，调用方不能只看阶段判断成功。

`indoor_explore` 指标包括耗时、已观测自由面积、可达前沿数、行进距离及保存的地图会话/清单路径。未知区域没有可信的总面积，因此不提供完成百分比。`road_network` 指标包括剩余路程、行进距离、当前边 ID、最终位姿、解析后的目标及吸附距离。未选中的指标结构保持 ROS 默认值。

`/<ns>/task_v2` 与 `/<ns>/task_status_v2` 都是逻辑接口名称；发布命令前必须先确认目标模式及对应订阅者已经启动。旧 `/task` 的现有定点导航能力不因这些消息定义而自动接入新协调器。
