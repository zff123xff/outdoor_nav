# 数据调试脚本与记录系统（Task 8）

一条命令启动“最小 SLAM 链路 + 全量数据记录”，用于 Task 0 的 baseline、Task 5 的
标定统计和日常调试。记录停止后，`bag/`、`csv/`、`meta/` 可直接回放和分析。

实现文件：

| 文件 | 作用 |
|---|---|
| `scripts/debug_record.sh` | start / stop / status / --force，前置检查与启停编排 |
| `scripts/debug_record.yaml` | 记录配置（目录、阈值、话题、namespace） |
| `src/slam/slam_debug_recorder/` | `slam_debug_recorder` 节点：订阅诊断话题写 CSV |
| `src/slam/slam_debug_recorder/launch/slam_debug.launch.py` | Livox + FAST-LIO 最小链路（可选 TF/RViz） |
| `src/slam/slam_debug_recorder/rviz/pose_debug.rviz` | 调试专用 RViz 位姿视图（TF/Odometry/轨迹/点云） |
| `tools/analyze_debug.py` | 读 `csv/` 输出分位数、超时率、漂移/门控统计 |
| `src/external_pkg/slam/LIO/FAST_LIO/msg/LioDebugInfo.msg` | `/lio_debug_info` 字段契约（FAST-LIO 在 `publish_debug_info=true` 时发布） |

---

## 1. 启动边界

`scripts/debug_record.sh start` 只启动以下节点：

| 节点 | 作用 |
|---|---|
| `livox_ros_driver2_node` | Mid-360 点云 + 内置 IMU |
| `fastlio_mapping`（名字 `fast_lio`） | SLAM 主节点，发布 `/lio_degeneracy`；Task 4 完成后发布 `/lio_debug_info` |
| `slam_debug_recorder` | 订阅诊断话题写 CSV |
| `static_transform_publisher`（可选） | `base_link`→`livox_frame`，默认开启 |
| `rviz2`（可选） | 脚本 `--rviz` 或 `view` 才启动；独立进程，不参与录制看门狗 |
| `go2w_driver`（可选） | 仅 `--with-driver`/`--all`；用于 cmd_vel 运动调试 |
| `foxglove_bridge`（可选） | 仅 `--with-foxglove`/`--all`；远程 3D 查看 |
| `rosbag record`（非 ROS 节点） | 全量原始话题 |

**默认不启动**：Nav2、controller/planner、task_pipeline、go2w_driver、其他感知节点。

可选的 `--with-driver` / `--with-foxglove` / `--start-ptp` / `--nx-env`（或
`--all`）会把**驱动、Foxglove、PTP、NX 环境**也交给本脚本，用于真机运动调试；
默认仍保持上面的最小边界。无论哪个开关都**不启动 Nav2 / controller / task_pipeline**。

`ptp4l` 是系统级服务，脚本只检查、不启动也不停止。SportModeState 由 Go2 固件
DDS（`/lf/sportmodestate`）或外部状态源提供，同样不在启动边界内。

> 与任务书原文的差异：本仓库是 ROS 2 Humble，日志/图检查用 `ros2 node list`、
> `ros2 topic list`；rosbag 格式是 ROS 2 的 bag 目录（`metadata.yaml` + `.db3`），
> 回放用 `ros2 bag play`。以下命令均按 ROS 2 写。

---

## 2. 快速开始

```bash
# 先 source ROS 和工作空间（脚本也会自动 source，但环境变量需由调用者保留）
source /opt/ros/humble/setup.bash
source install/local_setup.bash

# 记录 + 实时位姿窗口
./scripts/debug_record.sh start --purpose empty_lab_straight --rviz

# 或记录过程中再打开位姿窗口（不影响正在录制的 bag/CSV）
./scripts/debug_record.sh view

# 真机运动调试：把驱动/Foxglove/PTP/NX 环境也交给脚本
./scripts/debug_record.sh start --all --purpose straight_10m
# 等价于 --with-driver --with-foxglove --start-ptp --rviz
# （存在 deploy/nx/config.env 时再加 --nx-env）

# 另一个终端查看状态
./scripts/debug_record.sh status

# 正常停止（不要 kill -9）
./scripts/debug_record.sh stop
# 或在启动终端按 Ctrl+C

# 分析
/usr/bin/python3 tools/analyze_debug.py ~/slam_debug_data/YYYYMMDD_HHMMSS/csv
```

常用参数：

```bash
--purpose TEXT      写入 README.txt，默认 unspecified
--namespace NS      SLAM 命名空间，默认 robot_1
--duration SECONDS  到点自动停止（台架/验收用）
--data-root PATH    会话根目录，默认 ~/slam_debug_data
--force             上次异常退出后强制继续（会先收尾旧会话）
--skip-checks LIST  仅台架调试：ptp,ethtool,disk,yaml,sportmodestate,nodes,packages,all
--rviz / --no-rviz  是否同时打开 RViz 实时位姿视图（独立进程），默认 false
--rviz-config FILE  RViz 配置，默认包内 pose_debug.rviz
--min-free-gb N     覆盖最小磁盘空间
```

**baseline 与里程碑验收禁止使用 `--skip-checks`。**

---

## 2.1 实时位姿视图（RViz）

`--rviz` / `view` 启动的是**独立于录制流程**的 RViz 进程：

```bash
# 启动会话时一起打开
./scripts/debug_record.sh start --purpose empty_lab_straight --rviz

# 或会话运行中随时补开（会话结束后状态被清理，需新会话）
./scripts/debug_record.sh view --data-root ~/slam_debug_data
```

视图内容（`src/slam/slam_debug_recorder/rviz/pose_debug.rviz`）：

| 显示 | 内容 |
|---|---|
| TF | `robot_1/odom` → `robot_1/base_link` 坐标轴和帧名 |
| Odometry | `/robot_1/Odometry` 当前位姿（坐标轴箭头，协方差默认关闭） |
| Trajectory | `/robot_1/path` 历史轨迹 |
| CloudRegistered | `/robot_1/cloud_registered` 配准后点云（5 s 衰减） |
| Grid | 1 m 网格，便于目测漂移 |

实现细节：

- RViz 节点以 `/{namespace}` 运行，配置里的 `Odometry`/`path`/`cloud_registered`
  是**相对话题名**，自动解析到 `/robot_1/...`；
- 固定坐标系通过 `-f {namespace}/odom` 传入，避免复用 `fastlio.rviz` 的
  `camera_init` 导致 “Fixed Frame does not exist”；
- RViz 是可选进程：它退出或崩溃**不会**终止录制；`stop` 会顺带关闭它；
- 会话 `log/rviz.log` 保存 RViz 输出；
- 如果 `DISPLAY` 存在但 OpenGL/GLX 不可用，脚本会检测到并在 2 s 内告警、停止
  视图，**录制继续**；具体原因见 `log/rviz.log`；
- 远程/无显示器（Orin 常见）需要 X11 转发（`ssh -X`）或在本机有 `DISPLAY` 时
  使用 `view`；纯 headless 场景可改用 Foxglove（`foxglove_bridge`，本项目导航
  链已有该依赖，但本脚本暂未内置开关）。

自定义视图：复制 `pose_debug.rviz` 修改后通过 `--rviz-config` 或
`scripts/debug_record.yaml` 的 `rviz_config` 指向它。

---

## 2.2 可选：把调试相关节点也交给脚本

默认 `start` 只启动最小 SLAM 链路。以下开关按需组合；不选时行为与原来完全一致。

| 开关 | 额外启动/执行 | 说明 |
|---|---|---|
| `--with-driver` | `go2w_driver` | 订阅 `/{ns}/cmd_vel`，用于遥控/运动测试；不含 Nav2 |
| `--with-foxglove` | `foxglove_bridge` | 浏览器 3D 查看，适合 Orin headless；默认端口 8765 |
| `--start-ptp` | `sudo -n systemctl start <ptp_service>` | 仅在 PTP 未运行时尝试；需要免密 sudo；**停止时不关闭 PTP** |
| `--nx-env` | source `deploy/nx/env.sh` | 加载 CycloneDDS、`unitree_go`、`install_nx` 和 `deploy/nx/config.env` |
| `--all` | 以上四项 + `--rviz` | `deploy/nx/config.env` 存在时自动带 `--nx-env` |
| `--foxglove-port N` | 覆盖 Foxglove 端口 | 默认 8765 |

示例：

```bash
# 真机：驱动 + RViz + 自动起 PTP + NX 环境
./scripts/debug_record.sh start --nx-env --with-driver --start-ptp --rviz   --purpose straight_10m

# 便携手柄/遥控器已单独启动，只补 Foxglove
./scripts/debug_record.sh start --with-foxglove --foxglove-port 8765

# 一键（默认仍不启动 Nav2）
./scripts/debug_record.sh start --all --purpose all_debug
```

行为约定：

- `go2w_driver` / `foxglove_bridge` / RViz 都是**独立子进程**，不在录制看门狗内：
  它们退出不会中止 bag/CSV；`status` 会显示各自 PID；
- 停止顺序为 **driver → bag → recorder → Foxglove → RViz → SLAM launch**；
  先停 driver 依赖驱动自身的 `cmd_timeout_sec` 让机器人停下，急停仍用遥控器；
- `--with-driver` 需要 `go2w_driver` 包和硬件 DDS 环境；`--with-foxglove` 需要
  `foxglove_bridge`；缺包会在前置检查阶段明确报错（`--skip-checks packages`
  时才会跳过，用于台架）；
- `--nx-env` 需要 `deploy/nx/config.env` 和 `GO2W_NET_IFACE`，否则 `env.sh`
  会直接失败；它导出的 `ROBOT_NAMESPACE` 与 `--namespace` 不一致时会告警；
- Foxglove 监听 `0.0.0.0`，仅用于受控调试网络，不要在公网暴露；
- 以上开关仍**不包含** Nav2 / controller / planner / task_pipeline / lio_backend /
  `slam_occupancy_grid`：它们不属于“SLAM 位姿记录”最小闭环。需要建图/导航调试时
  应使用 `lidar_mapping` 入口，而不是把整个导航栈塞进本脚本。

---

## 3. 前置检查

`start` 在创建会话前依次检查；任一项失败都会打印原因并拒绝启动：

| # | 检查 | 通过条件 |
|---|---|---|
| 1 | ROS 包 | `fast_lio`、`slam_debug_recorder`、`livox_ros_driver2` 可解析 |
| 2 | PTP | 存在 `ptp4l -i enP8p1s0 -S` 进程；发现 `-H` 直接报错 |
| 3 | 网口能力 | `ethtool -T enP8p1s0` 与 `docs/time_sync_env.txt` 一致，且参考文件不是模板、含 `PTP Hardware Clock: none` |
| 4 | 磁盘 | 数据目录剩余 ≥ `min_free_gb`（默认 10 GB） |
| 5 | FAST-LIO YAML | 实际传给 launch 的 `mid360.yaml` 中 `mapping.lidar_update_enabled: true`；`fusion.yaml`/`fusion_test.yaml` 必须存在 |
| 6 | SportModeState | `sportmodestate_topic`（默认 `/lf/sportmodestate`）在 `ros2 topic list` 中可见，最多等 `readiness_timeout_s` |
| 7 | 节点冲突 | `/NS/fast_lio`、`/NS/livox_lidar_publisher`、`/slam_debug_recorder` 均未运行 |

`ethtool` 参考文件必须在 Orin NX 上生成。当前仓库里的 `docs/time_sync_env.txt`
是**模板**，脚本会明确拒绝启动，直到在目标机执行一次：

```bash
ethtool -T enP8p1s0 | tee docs/time_sync_env.txt
```

脚本随后把每次记录的实际输出写入 `meta/ethtool_T.txt`。

脚本把 `ROS_HOME`/`ROS_LOG_DIR` 指向会话目录（`log/ros_home`、`log/ros_log`），
因此磁盘检查覆盖真正会增长的录制目录；`~/.ros` 不再被本会话写入。

---

## 4. 目录结构

```text
~/slam_debug_data/YYYYMMDD_HHMMSS/
├── bag/
│   └── slam_YYYYMMDD_HHMMSS/          # ROS 2 bag 目录
│       ├── metadata.yaml
│       └── slam_YYYYMMDD_HHMMSS_0.db3
├── csv/
│   ├── degeneracy.csv[.0001.csv...]
│   ├── time_sync.csv
│   ├── zupt.csv
│   ├── gating.csv
│   └── odom.csv
├── log/
│   ├── fast_lio.log
│   ├── recorder.log
│   ├── bag.log
│   ├── watchdog.log
│   ├── rviz.log                       # 可选 RViz 位姿视图
│   ├── ptp4l.log
│   ├── ros_home/ , ros_log/           # 本会话隔离的 ROS 日志/守护进程目录
│   └── ...
├── meta/
│   ├── config_snapshot.yaml           # mid360/fusion/debug_record YAML 的实际内容
│   ├── launch_snapshot.txt            # 实际执行的 launch/recorder/bag 命令与参数
│   ├── git_commit.txt                 # workspace 与 FAST_LIO 的 commit + dirty 数
│   ├── ethtool_T.txt                  # 本次 ethtool -T 原始输出
│   ├── rosbag_info.txt                # 停止后 ros2 bag info
│   ├── env.txt                        # ROS 版本、内核、主机名、RMW、PTP 模式
│   ├── topics_at_start.txt            # 启动时可见话题
│   └── stop_reason.txt                # 停止原因、失败节点、时长
└── README.txt                         # purpose + 可直接执行的回放/分析命令
```

`README.txt` 示例：

```text
purpose: empty_lab_straight
replay:  ros2 bag play "/home/.../bag/slam_20261130_145046"
analyze: /usr/bin/python3 "/home/.../tools/analyze_debug.py" "/home/.../csv"
```

---

## 5. 记录内容

### 5.1 rosbag

默认记录（`scripts/debug_record.yaml: bag_topics`）：

```text
/{ns}/livox/lidar
/{ns}/livox/imu
/{ns}/Odometry
/{ns}/cloud_registered
/{ns}/path
/tf
/tf_static
/lf/sportmodestate        # 由 sportmodestate_topic 配置
/{ns}/lio_degeneracy
/{ns}/lio_debug_info
```

`{ns}` 默认 `robot_1`。任务书原文使用根话题 `/livox/lidar`、`/Odometry`，是因为
本仓库全链路做了命名空间隔离；脚本通过 `namespace` 参数统一处理。

不存在的话题不会让 `ros2 bag record` 失败，只是该话题没有数据（例如 Task 4 之前
的 `/lio_debug_info`）。

### 5.2 CSV

由 `slam_debug_recorder` 订阅后写入。**FAST-LIO 主线程不写任何 CSV。**

| 文件 | 行来源 | 字段 |
|---|---|---|
| `degeneracy.csv` | `/lio_degeneracy` | `stamp,valid,effective_points,residual_mean,lambda0_n,lambda1_n,lambda2_n,lambda_ratio,weak_dir_body_x,weak_dir_body_y,weak_dir_body_z,ground_dominant,level,confidence`（`level` **仅诊断**，不参与融合） |
| `time_sync.csv` | SportModeState（原始）或 `/lio_debug_info`（查询字段） | `stamp,sport_header_stamp,sport_received_stamp,header_minus_received,query_time,query_diff,timeout,ptp_offset` |
| `zupt.csv` | `/lio_debug_info` | `stamp,zupt_active,v_body_norm,yaw_speed,gyro_var`（`gyro_var` 当前无消息字段来源，写空） |
| `gating.csv` | `/lio_debug_info` | `stamp,p_vel_x,p_vel_y,p_vel_z,sport_vel_b_x,sport_vel_b_y,sport_vel_b_z,lio_vel_b_x,lio_vel_b_y,lio_vel_b_z,innov_norm,gate_result,cov_used_xx,cov_used_yy,cov_used_zz,source,w_lidar_0,w_lidar_1,w_lidar_2,w_sport_0,w_sport_1,w_sport_2,c_pvel` |
| `odom.csv` | `/Odometry` | `stamp,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,p_vel_xx,p_vel_yy,p_vel_zz`（`p_vel_*` 取 twist 协方差对角） |

约定：

- 布尔写 `1/0`，缺失或非有限值写空单元格，**不补零、不编造**。
- `time_sync.csv` 的 `ptp_offset` 没有现成数据源，保持空。
- `time_sync.csv` 在 SportModeState 超时（默认 0.3 s）时每秒写一行 `timeout=1`；
  `query_time/query_diff` 只有在 `/lio_debug_info` 存在时才有值，`ptp_offset`
  当前没有数据源，保持空。
- `/lio_debug_info` 存在时，原始 SportModeState 行在调试帧新鲜期（默认 2 s）内被
  抑制，避免重复行。
- `gating.csv` 的 `source` 由 `gate_result/skip_reason` 映射：
  `none / zupt / sport_vel / nonholo / skip_timeout / skip_innov /
  skip_no_degen / skip_invalid_state`。任务书列出的 `skip_invalid_state` 是
  `skip_reason=4` 的扩展值，便于发现“融合状态无效”。
- `w_lidar_k` / `w_sport_k` 是 v1.2 连续几何谱映射的输出（k 对应
  `/lio_degeneracy` 升序特征方向）；`c_pvel` 是 P_vel 标量置信度。
- 行缓冲：每条消息 `flush`；崩溃/断电最多丢最后几行。
- 切分：单文件超过 `csv_max_mb`（默认 200 MB）后写 `degeneracy.0001.csv` 等；
  `analyze_debug.py` 会按序号合并。

### 5.3 `/lio_debug_info`

字段契约见 `src/external_pkg/slam/LIO/FAST_LIO/msg/LioDebugInfo.msg`。
FAST-LIO 在 `publish_debug_info=true` 时按激光帧发布（默认 false，
`slam_debug.launch.py` 默认传 true）。每帧携带本帧的门控结果、实际注入的
`cov_used`、`P_vel`、`sport_vel_b/lio_vel_b`、`innov_norm`、`zupt_active`。

`fusion_config`（默认 `fast_lio/config/fusion.yaml`）在 `lio_config` 之后加载。
台架验证门控时可指向 `fusion_test.yaml`：

```bash
# scripts/debug_record.yaml
fusion_config: "{ws}/install/fast_lio/share/fast_lio/config/fusion_test.yaml"
```

`/lio_debug_info` 同时携带 `w_lidar[3]`、`w_sport[3]`、`c_pvel`，对应
`gating.csv` 末尾三组列。`level`、`degen_cond_thresh`、`K_enter/K_exit` 只用于
诊断/日志，不参与融合权重。

注意：`zupt.enable` / `sport_vel.enable` / `nonholo.enable` 当前默认关闭。
三者都关闭时，`/lio_debug_info` 仍会发布，但 `gate_result=0`、
`gating.csv` 的 `source=none`，表示“没有执行融合门控”，而不是“融合失败”。
要验证门控统计，需先在 FAST-LIO YAML 中按 Task 3/4 的保守值启用对应开关。

在 Task 4 发布逻辑（本节）落地前，M0 允许 `gating.csv`/`zupt.csv` 只有表头；
现在发布器已随 Task 8 补齐，这两个文件在 SLAM 正常运行时会有数据行。

---

## 6. 启停顺序与异常处理

### 启动顺序

1. 前置检查；
2. 建会话目录，写 `meta/`（config/git/ethtool/env/launch）；
3. `ros2 launch ... slam_debug.launch.py`（`start_recorder:=false`）；
4. `slam_debug_recorder`；
5. `ros2 bag record`；
6. 等 `required_topics`（默认 `/{ns}/Odometry`、`/{ns}/lio_degeneracy`）出现；
   超时则停止会话，避免录到无效数据；
7. 每 `watchdog_interval_s`（默认 10 s）检查三个进程存活；任一退出即触发停止。

### 停止顺序

1. `go2w_driver`（若开启）收到 SIGINT，先让机器人停止接收命令；
2. `rosbag record` 收到 SIGINT，等待 flush（`stop_timeout_s`，默认 30 s）；
3. `slam_debug_recorder` 收到 SIGINT，flush CSV；
4. Foxglove / RViz（若开启）收到 SIGINT，不影响数据；
5. `ros2 launch` 收到 SIGINT，关闭 FAST-LIO/Livox/静态 TF；10 s 不退再 SIGTERM；
6. **不停止 `ptp4l`**；
7. 写 `meta/rosbag_info.txt`、`meta/stop_reason.txt`、`README.txt`；
8. 打印会话路径和大小。

脚本从不使用 `SIGKILL`。`Ctrl+C` 只发给脚本（子进程通过 `setsid` 独立成组），
因此不会打乱停止顺序。

### 异常退出

- 启动时发现 `session.env` 但记录的脚本进程已死：提示“上次异常退出”，要求
  `--force`。
- `--force` 会先用记录下来的 PID 按顺序收尾旧会话（bag→recorder→launch），补写
  旧会话的 `rosbag_info.txt`/`README.txt`/`stop_reason.txt`，然后开始新会话。
- 发现未清理的 `*.lock` 同样要求 `--force`。
- 外部 `stop`：若原脚本还活着，发 SIGTERM 让它走完整停止流程；若脚本已死，
  `stop` 自己按状态文件收尾。

---

## 7. 分析

```bash
/usr/bin/python3 tools/analyze_debug.py <session>/csv
/usr/bin/python3 tools/analyze_debug.py <session>/csv --json report.json
```

输出：

- **degeneracy**：行数、valid 比例、level 分布、ground_dominant 比例、
  residual/lambda_ratio/confidence/effective_points 分位数；
- **time_sync**：`|header-received|` 与 `query_diff` 分位数（ms）、timeout 比例、
  带 SportModeState 的行数；
- **zupt**：触发比例、`v_body_norm` 分位数；
- **gating**：`source` 计数、`innov_norm` 分位数、`w_lidar/w_sport/c_pvel`
  分位数、`|sport_vel-lio_vel|` 分位数（速度观测漂移代理）；
- **odom**：时长、路径长度、位移、直线度、末位置、速度分位数、`P_vel` 对角。

空文件/缺列会明确标注，不会报“0 漂移”。

---

## 8. 回放与一致性

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 bag play <session>/bag/slam_YYYYMMDD_HHMMSS
```

回放一致性检查：

1. `ros2 bag info` 中 `/lio_degeneracy` 的消息数与 `degeneracy.csv` 行数一致
   （或差最后几行，取决于停止时机）。
2. `ros2 topic echo /robot_1/lio_degeneracy --field header.stamp` 与 CSV 第一列
   同一量级、同一时间基准（LiDAR 结束时间/软件 PTP）。
3. `time_sync.csv` 的 `timeout` 行对应回放中缺失 SportModeState 的时段。

---

## 9. 验收命令

```bash
# 1. 启动边界：只应有 SLAM 必要节点（加 --rviz 时多一个 /robot_1/rviz2）
./scripts/debug_record.sh start --purpose acceptance --rviz
ros2 node list
# 应出现 /robot_1/rviz2，窗口显示 TF 坐标轴、Odometry、轨迹和点云
# 期望：/robot_1/fast_lio、/robot_1/livox_lidar_publisher、/slam_debug_recorder
#       /robot_1/debug_base_link_to_lidar_tf（静态 TF）；无 Nav2 节点

# 2. 前置检查：停掉 PTP 后拒绝启动
sudo systemctl stop ptp4l-master.service
./scripts/debug_record.sh start      # 必须非 0，提示 PTP 未运行
sudo systemctl start ptp4l-master.service

# 2b. 台架验证门控数据：把 fusion_config 指向 fusion_test.yaml
#     （默认 fusion.yaml 的三个 fusion 开关为 false，gating.csv 只会是 source=none）

# 3. 3 分钟记录 + 完整性
./scripts/debug_record.sh start --duration 180 --purpose m0_baseline
ls <session>/csv/*.csv
ros2 bag info <session>/bag/slam_*
ls <session>/meta

# 4. 优雅停止
#    启动终端 Ctrl+C（或 ./scripts/debug_record.sh stop），检查 bag 可读、
#    CSV 末行时间戳接近停止时刻、README 中 replay/analyze 命令可执行。

# 5. 异常退出
kill -9 <启动脚本 pid>
./scripts/debug_record.sh start      # 提示上次异常退出
./scripts/debug_record.sh start --force

# 6. 磁盘保护
#    把 min_free_gb 调大或塞满磁盘，start 必须拒绝并说明剩余空间。
```

---

## 10. 故障排查

| 现象 | 原因/处理 |
|---|---|
| `PTP Master 未运行` | `sudo systemctl start ptp4l-master.service`，或 `sudo bash scripts/ptp4l_master.sh` |
| 检测到 `-H` | `enP8p1s0` 无 PHC，必须 `-S`；改 systemd/脚本后重启 |
| `ethtool 不可用` / 参考是模板 | 在 Orin 上执行 `ethtool -T enP8p1s0 | tee docs/time_sync_env.txt` |
| `mapping.lidar_update_enabled=false` | 用配置中的 `lio_config` 修正为 true；否则 Odometry 只是惯性递推 |
| `未发现 SportModeState` | 先启动 Go2 状态源；确认 `ros2 topic list | grep sport` 看到 `/lf/sportmodestate` |
| 启动后 `required_topics` 超时 | 看 `log/fast_lio.log`：驱动未连上/FAST-LIO 崩溃/unitree_go 运行库缺失 |
| `launch 未在 10s 内退出` | 某节点未响应 SIGINT，脚本已补 SIGTERM；检查 `log/fast_lio.log`，不要 kill -9 |
| bag 无法 `ros2 bag info` | 多半是 kill -9 或磁盘满；保留现场，检查 `log/bag.log` 和 `df -h` |
| recorder 只有 timeout 行 | 正常台架现象：没有 SportModeState；机器人上应出现 sport 行 |
| RViz 报 “Fixed Frame does not exist” | 用 `--rviz`/`view`（自动传 `-f {ns}/odom`），不要直接用 fastlio.rviz；确认 TF 有 `{ns}/odom` |
| RViz 不启动 / GLX 错误 | 需要 X11/GL；`ssh -X` 或在本机桌面运行 `view`；Orin headless 可用 `--with-foxglove` |
| `with_driver=true` 但找不到 go2w_driver | 用 `--nx-env` 加载 `install_nx`，或先 source `deploy/nx/env.sh` |
| `--start-ptp` 失败 | 需要免密 `sudo -n systemctl start ptp4l-master.service`；否则手动启动 |
| Foxglove 连不上 | 确认 Orin 防火墙/端口 8765，客户端连 `ws://<orin-ip>:8765` |

---

## 11. 里程碑使用

| 里程碑 | Task 8 状态 |
|---|---|
| **M0** | 脚本骨架：前置检查、目录、bag、5 个 CSV（可为空）、优雅停止；baseline 用本脚本采集 |
| **M1** | `slam_debug_recorder` 写 `degeneracy.csv`（已可用） |
| **M2** | `time_sync.csv` 的 SportModeState 行（依赖 unitree_go 话题；本机已验证超时行） |
| **M3** | `/lio_debug_info` 已随本实现发布；启用 fusion 开关后 `gating.csv`、`zupt.csv` 有完整数据（含 `w_lidar/w_sport/c_pvel`） |
| **M4** | `tools/analyze_debug.py` 直接读 `csv/` 生成标定统计 |

Task 5 的标定报告应引用：`meta/git_commit.txt`、`meta/config_snapshot.yaml`、
`meta/rosbag_info.txt`，并在报告中注明软件 PTP 精度上限（0.3–2 ms）。
