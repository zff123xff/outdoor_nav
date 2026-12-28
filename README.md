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

### 增量建图：LIO 主导写图，NDT 仅校正

- 初始或手动重定位使用原始 PCD。正常 NDT 匹配采用同一分块 WorkingMap 的独立可信 reference 视图，仅在独立匹配成功且历史修改通过漂移、时间戳、同体素一致性检查后更新。实时 LIO 写入不直接进入 NDT 目标，禁止当前/未来帧自匹配；版本刷新默认 1 s，跟踪匹配默认最多 2 Hz。
- FAST-LIO 独立 latest-only worker 使用最后有效 map→odom 校正、精确时间戳几何质量及协方差，在累计漂移预算内**直接写入可预览、可保存的 WorkingMap**（默认证据频率 5 Hz）。NDT 拒绝/迟到不再清空占据或空闲证据，不暂停 LIO 写图。
- 三次占据观测才能新增或覆盖，五次空闲观测才能删除。旧体素覆盖/删除需要更严格位置/角度漂移预算，且按实际观测距离限制端点漂移代理（默认 0.20 m）；真实前向射线、起终点余量、同帧命中和遮挡否决保留。位置风险超过较宽预算或 LIO 退化/输入间隔异常才暂停写入；风险模型是未标定的保守代理，不是统计误差保证。
- 原临时层改为**已经写入的地图变更、尚未取得 NDT reference 资格的有界日志**，不参与实际写入门控。日志满时只拒绝追踪更多 NDT 资格，不拒绝真实 WorkingMap 新增。独立 reference COW 分块与实时 WorkingMap 共享原始底图，三者分配同一 LRU 内存预算，均可落盘。
- Foxglove `mapping/slam/mapping_cloud` 展示实时正式 WorkingMap；旧 `mapping/slam/incremental_tentative_cloud` 保留兼容性，展示有记录的待 reference 验证的占据修改（已在实时地图内）。`write_state`/ `lio_write_state` 与 `ndt_state` 独立，`map_revision` 可在 NDT 拒绝时增长，`reference_revision` 只在历史修改获得 reference 资格时增长。`pending_reference_edits`、`validated_reference_edits`、`untracked_reference_edits`、`old_edit_max_range_m` 便于诊断；旧 tentative/promoted 字段仅为兼容。
- 保存无需最近 NDT 成功；`optimized_map.pcd` 包含 LIO 实时写入的全部几何，`ndt_reference_map.pcd` 是独立验证视图，两者在同一暂停写入窗口导出。metadata 明确标记实时地图可能含未独立验证几何。后续若选择实时 PCD 为新底图，等同于操作者接受其坐标质量，需人工检查。没有全局位姿图优化，不回溯重投影已写入体素；NDT 仅调整以后采集的位姿。大跳变拒绝普通跟踪校正但保留有效 LIO 会话。可选二维栅格仍是独立实时 SLAM 栅格。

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
