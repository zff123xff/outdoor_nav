# 任务接口与执行

本页记录公共任务协议；源码状态、启动模式、执行细节和参数完整表见
[开发交接总览](DEVELOPER_HANDOVER.md)。ROS CLI 示例见 [PRIMITIVE_ROS_EXAMPLES.md](PRIMITIVE_ROS_EXAMPLES.md)。

## 公共入口

发布到 `/<namespace>/task`，类型 `task_interfaces/msg/Task`。命名空间默认 `robot_1`。

```text
uint16 task_id
bool cancel
string[] targets
float32[] waypoints
float32[] center
float64 length_m
float64 width_m
float64 yaw_deg
int16 gait_speed
int16 air_route
uint8 mission_seq_id
```

`task_id` 是固定任务类型编号，不存在 `task_type` 字段。当前接受 140、141、142、143、145。
`mission_seq_id` 是本次任务的 0–255 序号，回传状态的 `task_id` 使用其十进制字符串；未提供时默认为 0。GPS 数组按
`[latitude, longitude, altitude]` 重复排列；`center` 是一个 GPS 三元组。坐标经纬度是度、高度是米；
`yaw_deg` 是 ENU 东向逆时针角度。GPS 数组的公共消息类型是 float32，需考虑量化。
`gait_speed` 和 `air_route` 是预留字段，不影响当前执行行为。

| ID | 任务 | 必需字段 |
|---:|---|---|
| 140 | 定点导航 | `waypoints` 一个 GPS 点 |
| 141 | 两点巡线一轮 | `waypoints` 两个 GPS 点 |
| 142 | 区域搜索 | `center`、`length_m`、`width_m`、可选 `yaw_deg` |
| 143 | 目标观察巡检 | 默认目标批次模式无需坐标；区域搜索巡检模式还需 area 字段 |
| 145 | 多航点 | `waypoints` 至少一个 GPS 点，按数组顺序执行 |

调度器只保留一个当前任务。收到普通任务时，若当前任务尚未结束就直接回报 `rejected`；空闲时才校验参数并接收执行。
取消消息只需同编号 `task_id` 和 `cancel: true`；若提供非零 `mission_seq_id`，还必须匹配当前任务序号（0 保留旧版按类型取消语义）。只有确认子 Action
终态并完成相关清理后才接收新任务。

Operator 的 GPS 任务（140/141/145）同样发送到公共 `task` 话题，不再提供独立的 `gps_task` Action；Operator RPC 只负责检查和转发。

## GPS 参考原点与坐标系

- 140、141、145 及 GPS 区域任务 142（包括 143 的区域搜索阶段）在执行前读取
  `nav2_input_bridge/get_parameters` 的 `reference_latitude`、`reference_longitude`、
  `reference_altitude` 和 `goal_output_frame`，验证坐标系与参数类型，并保留旧版 (0,0) 未配置原点检查。141 的完整往返
  使用同一任务参考原点。直接发布公共 `task` 话题也经过这些检查。
- 普通 GPS 模式的 ENU 为 `<ns>/map`；GPS 路网模式的 ENU 为 `<ns>/odom`，
  第一个路网参考节点为 ENU 原点，路网与 PCD 始终保留原始 map 坐标。
  定点/巡线/多点目标在 ENU 发布，路网 navigator 根据 TF 变换到 map；
  区域搜索将中心和方向一起变换到 map，仍使用 Co-Search 规划。
- 143 的 `targets/assigned`、`targets/search_assigned` 目标 XYZ 以及观察到达
  回报均使用本机器人 `<ns>/map`（米）。消息不带 frame_id；GPS 路网模式下，
  外部发送方必须先将地理 ENU（odom）转换成点云 map，不能将 ENU 数值直接作为
  map 坐标，也不能将已经是 map 的目标再次旋转。现有 ROS 消息格式不变。

## 状态

- `/<namespace>/robot_task_status`：`task_interfaces/msg/TaskStatus`，约 1 Hz。活动任务进度 1–99，终态 100；
  `failures` 表示失败。活动及终态的 `task_id` 为 `mission_seq_id` 的十进制字符串，空闲 ID 为字符串 `"0"`。
- `/<namespace>/task_feedback`：`std_msgs/msg/String` JSON 事件，包含 `accepted`、`executing`、`rejected`、终态及错误信息；事件附带 `mission_seq_id` 与 `cancel` 供 Operator 关联。
- MQTT 可选输入 `robots/<namespace>/task`，输出 `robots/<namespace>/taskstatus` 和 task_feedback；默认关闭。

只看 progress=100 不能判定成功；还要看 task_feedback 的 `completed`/`failed`/`rejected`。

## 检测类别文件

142 和 143 在对应 Action 真正下发前，把 `targets` 原子写入
`/home/nhy/outdoor_nav_1105/src/yolo_detector/config/detection_targets.yaml`；140、141 和 145 不写。
结束后保留最后一次设置；下一次 142/143 覆盖，空数组使 YOLO 暂停推理。文件写失败时任务不会下发。
YOLO 与 dispatcher 通过 launch 参数 `yolo_targets_file` 使用同一路径。

## 143 说明

143 有 `target_inspection` 目标批次巡检和 `search_inspection` 区域搜索巡检两种代码路径；
后者需提供与 142 一样的区域参数，以 `targets/markers` 触发暂停、接近、到达上报、停留和恢复。
板卡 `simulation.launch.py` 目前将 `simulation_targets` 和 `target_interaction_enabled` 固定传为 true，
dispatcher 优先选择旧的仿真目标交互路径。因此仅设置 `inspection_search_mode:=true` 不能保证进入
`search_inspection`。在 launch 优先级修正并联调前，应把这一模式视为未验证；详见
[仿真目标巡检](SIMULATION_TARGETS.md)。

143 当前仅用于观察和到达上报，不包含武器控制或打击接口。

## 构建

板卡所有权要求是源码及构建产物属于 `nhy`。消息定义变化要一起构建接口包和全部消费者；不可混用旧的
generated type support。接口迁移脚本和构建命令以板卡工作树内的 `scripts/dev/rebuild_task_protocol.sh`、
`build.sh` 为准。不要在 root 环境下直接 build。
