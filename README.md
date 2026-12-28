# Outdoor Nav：室内外连续导航与增量建图

Go2-W / MID360 / Jetson / Pixhawk 6C（PX4 EKF2）/ ROS 2 Humble。
本分支是在 `feature/incremental-block-mapping` 的 WorkingMap 实现上进行的架构重构开发版。**尚未通过 ROS 编译、仿真或真机验收，默认关闭运动授权及自动 FCU 参数写入。** 不将本分支直接用于正常运行。

## 系统框架

```mermaid
flowchart TD
  MID360 --> L[常驻 FAST-LIO]
  MID360 --> M[独立建图 FAST-LIO]
  L --> V[IMU 传播 / 速度与位置辅助]
  L --> N[NDT 地图匹配 + 几何质量门控]
  N --> V
  A[net.yaml 地理锚点] --> V
  V --> E[PX4 EKF2]
  RTK --> E
  E --> S[会话管理 / ENU 到 map]
  S --> B[nav2_input_bridge]
  B --> P[Omni A* / 路网规划]
  P --> T[TEB 局部规划]
  T --> G[速度门控]
  G --> Go2W
  M --> W[新建地图 / 分块增量 WorkingMap]
  W --> F[新版本 PCD]
```

硬件待机保持常驻 FAST-LIO 和独立速度观测；建图时启动第二实例，导航时只启动 NDT 后端，两者互斥。
两种导航模式共享 PCD、路网、代价地图、任务流水线；纯雷达融合导航关闭 FCU GPS 融合，GPS+雷达模式使用现有 GPS 融合配置。RTK 丢失或恢复由 EKF 管理，不切换导航进程。

### 坐标与接口

- 原始 PCD 坐标不改变。以 net.yaml 第一条 GPS 参考节点为 ENU 原点，至少两个有效参考点拟合平面旋转和平移，不优化尺度。
- 常驻 LIO：`/robot_1/Odometry`（内部 `lio_internal`），`cloud_registered_body`、`imu_propagation_seed`。
- 建图：`mapping/Odometry`、`mapping/cloud_registered_body`、`mapping/backend_status`、`mapping/optimize_and_save_map` 及 `mapping/tf` 私有动态 TF。
- NDT `localization_correction` 提供 map←lio_internal，辅助桥传播独立位置、速度至 `mavros/odometry/out`。
- 公共导航 map→odom 静态单位阵；会话将飞控 ENU 转为 map 坐标，通过 `navigation/fused_odom` 输入桥唯一发布 odom→base_link。
- 地图坐标目标与 GPS 目标均在原始 map 坐标下进入相同全局/局部规划器。GPS 单点、往返巡线及多点任务复用 task_pipeline。

### 算法

| 模块 | 算法 / 实现 |
| --- | --- |
| LIO | FAST-LIO：IMU 传播、运动去畸变、iKD-Tree 点面匹配、迭代误差状态 KF |
| 前端退化 | 归一化 6 自由度几何信息矩阵谱分解；弱奇异测量方向同时降权雅可比及残差 |
| 后端定位 | NDT、局部地图裁剪、匹配支持率 / 鲁棒距离 / 几何特征值比；严重退化拒绝，正常跟踪弱方向创新投影降权 |
| 新建地图 | 关键帧、NDT 回环、保存时 Ceres 位姿图优化与体素重建 |
| 增量建图 | 保留旧 PCD 坐标；WorkingMap 分块体素、LRU 磁盘缓存、射线自由证据移除旧体素；拒绝弱几何写入，不重做全局位姿图优化 |
| 全局规划 | Omni A*，或双向路网拓扑 + Omni A* 接入/退出 |
| 局部规划 | TEB、机器人轮廓、二值障碍代价地图、硬碰撞检查及时间戳速度门控 |

### 增量建图匹配目标

- 初始及手动重新定位只匹配原始 PCD；全局校正成功提交后，正常跟踪改为匹配已确认的合并 WorkingMap（包含新增、覆盖及删除结果）。
- 匹配 worker 在本帧写入前裁剪独立目标快照；地图写入批次更新版本号。仅版本变化触发的快照重建默认每 1 秒最多一次（`incremental_mapping.ndt_target_refresh_period_s`），移动超过原有 2 m 裁剪裕量、目标来源切换或新重定位请求立即刷新。
- `mapping/slam/incremental_mapping_status` 提供 `map_revision`、`ndt_target_source`（最近一次已评估的 prior/working，尚未评估为 none）及 `ndt_target_revision`；预览与最近一次匹配快照异步，版本允许滞后。
- FAST-LIO 精确配对的点云/里程计由独立 latest-only worker 高频处理；正常 NDT 跟踪默认最多 2 Hz（`incremental_mapping.ndt_period_s`），初始重定位不受该限频约束。建图私有 map→odom 由高频里程计时间戳发布，迟到的 NDT 结果不倒写历史 TF。
- 临时层仅收集有可信 FAST-LIO 几何、有效位姿协方差的占据观测，取消固定锚点 5 s / 3 m 截断；改用单调漂移预算（采样路径长度、转角、经过时间，以及相对锚点的协方差增长），默认平移 0.50 m / 转角 0.20 rad；单次连续可信输入断开超过 2 s 则冻结。点云范围 15 m、临时证据体素硬上限 12 万（独立参数 `tentative_max_voxels`）。初始未定位、退化、校正跳变或超出边界均不能继续累积；触发不确定性或连续输入间隔边界时冻结既有临时预览（不再累积或合并），直到下一次 NDT 锚定、重定位或保存时清除；临时数据不参与 NDT 目标、不覆盖或删除旧体素，也不保存到 PCD。
- 临时层三次确认的体素在当前可信会话内保留，未确认票据仍按原 5 s 窗口过期；达到容量后不再新增体素，但允许已有候选继续确认。独立 NDT 成功后，还需通过更严格的会话漂移预算（默认 0.30 m / 0.10 rad），仅合并早于匹配帧、至少三次确认且校正位移不超过半体素、仍落在同一体素的新增点；正式覆盖和射线删除仍需要强几何的 NDT 匹配，删除保留五次空闲观测。正常跟踪突然跳变（位姿创新超过两体素或 0.1 rad）拒绝提交；手动重定位可重建锚点，但丢弃临时证据。
- 在 Foxglove 中叠加 `mapping/slam/incremental_tentative_cloud`（三次确认但尚未合并的候选）和 `mapping/slam/mapping_cloud`（正式地图）；状态包含 `lio_write_state`（`bounded_uncertainty` / `bounded_input_gap` 区分触发边界）、`tentative_voxels`、`tentative_confirmed_voxels`、`tentative_frozen`、`promoted_voxels`、`lio_drift_position_m`、`lio_drift_angle_rad`、`lio_path_length_m`、`lio_anchor_elapsed_s`、`tentative_capacity_limited`、`last_promotion_result`。保存前丢弃临时层，等待下一次 NDT 建立新的临时层锚点。完全离开已确认地图且无法重新匹配时，不会永久提交未知区域；需要重新获得重叠。 漂移预算是可调的保守风险代理而非经标定的统计协方差或误差上界：FAST-LIO 相邻后验相关，不能直接相加；使用正向协方差增长与质量缩放的路径/时间/转角累积量，禁止协方差下降返还预算。独立 NDT 端点校正不能证明长轨迹内部无漂移，超合并预算的候选不予永久写入。增量建图不做全局位姿图优化。若选择保存二维栅格，它仍是独立的 live SLAM 栅格，未经上述 PCD 体素验证；需要纯验证几何时使用 PCD-only。

## 安装与启动

Ubuntu 22.04、ROS Humble。使用同一个 colcon `build/`、`install/`，不混用不同版本的 nav2、MAVROS 消息 ABI。
在 Jetson 可使用 `bash deploy/nx/install.sh all` 安装依赖并构建；已有环境用 colcon 构建全部受影响包（包括 outdoor_operator 和 nav2_msgs）。

```bash
cp deploy/nx/autostart/robot.env.example deploy/nx/autostart/robot.env
# 编辑网口、ROS 和 Unitree/Livox setup 路径、FCU 串口及 Foxglove 地址。
bash launch_real.sh hardware
# 另一个终端启动独立 Operator，端口 8765
bash launch_real.sh operator
```

也可一次安装两个 systemd 服务（不自动重启现有运动进程）：

```bash
sudo bash deploy/nx/autostart/install.sh
bash deploy/nx/autostart/service.sh start
bash deploy/nx/autostart/service.sh status
bash deploy/nx/autostart/service.sh logs
bash deploy/nx/autostart/service.sh stop
```

仿真只运行 `bash launch_sim.sh` 启动 Operator；仿真平台独立提供对应命名空间的 MID360、常驻 LIO、FCU 等兼容接口。
本轮没有完成外部模拟器接口联调，不启动物理硬件进程。真机启动、仿真启动均通过同一个 Operator 编排模式。

## 操作流程

1. Foxglove 连接机器人可信网络上的 8765，载入 `tools/foxglove_operator` 扩展及布局。
2. **建图**：选择新目录（新建）或旧 PCD（增量）；如需旧图对齐，在 3D 中设置初始位置和朝向。确认后端状态与写入状态后再采集；保存到新目录。
3. 在路网编辑中维护节点、双向边、GPS 参考节点；至少两个非重合有效锚点才能开始统一导航。
4. **导航**：选择纯雷达或 GPS+雷达融合、PCD、Omni A* 或路网规划；会话确认 FCU 原点，启动 NDT；原始 GNSS 定位质量合格时尝试自动初值，否则手工设定。成功后打开位置辅助。
5. 仅在融合状态、odom、TF、点云及 action 就绪后发送单点或巡线任务。停止模式清除 NDT 校正及位置租约；硬件仍持续工作。
6. 检查 `navigation/fusion_status`、`navigation/localization_status`、`backend_status`、`lio_velocity/status`。

自动写 PX4 参数需显式设置 `OPERATOR_ALLOW_FCU_PARAMETER_WRITES=true`，且先核对对应固件的 EKF2 参数、航向/高度来源及融合标志；未验证前保持 false。当前会话判断基于参数回读、估计器健康及位置一致性，不等同于 PX4 已确认每一个外部位置观测被融合。

## 验证与排障

见 [开发调试总结](docs/DEVELOPMENT_DEBUGGING.md)。此开发版优先进行停机/无运动测试，随后才允许模拟器和真机闭环运动。
