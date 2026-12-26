# 开发调试：当前保留的机制及验收

本文件仅列出当前源码保留的机制；不代表每一种异常均已在最新整合版本复现与验证。

| 问题 | 当前实现与处理 |
| --- | --- |
| ROS overlay ABI 混用、运行时崩溃 | 单个 colcon install；先核对 ROS、Unitree、Livox 环境以及实际 loaded library。改变消息或 Nav2 ABI 时一起重新构建依赖包。 |
| 真机 systemd 与手动启动环境不同 | 两个服务直接调用 launch_real.sh 的 hardware/operator 子命令；共享 robot.env；网络未就绪不启动硬件，120 秒内最多 3 次服务启动尝试。 |
| 操作台重启误杀常驻 LIO | external_navigation_cleanup.py 仅清理允许列表里的导航/建图节点和已识别进程，不包括常驻 fast_lio。 |
| RTSP 启动参数覆盖 | hardware.launch.py 使用 scoped GroupAction 将相机参数与共享导航参数隔离；检查实际运行节点的 preview_hz。 |
| FAST-LIO 点云/IMU 时间错位 | 使用原始采样时间、去畸变及完整原始状态 seed，有限时域 IMU 传播；异步 latest-only body 点云保留原观测戳，过期丢弃。 |
| 位姿与速度参考点不一致 | 统一完整 SE(3) 外参、杆臂速度转换、协方差变换，不通过欧拉角加减或改 frame_id 伪装转换。 |
| 开阔区域退化 | FAST-LIO 测量方向降权；NDT 支持率、鲁棒残差、几何谱检查、已定位后的弱方向校正降权；首次重定位和增量写入要求较强几何。 |
| NDT 暂时失败 | 保留最后有效校正，使用 LIO 推算；后端明确撤销、LIO 断流、会话退出或飞控跳变则不开放运动。 |
| 飞控原点不一致 | 使用第一参考节点，每秒请求设置并等待新鲜 gp_origin 回读；不一致不发布导航位姿，不通过 offset 补偿绕过启动条件。 |
| GPS 路网与 PCD 坐标错位 | 以 net.yaml 原点和旋转统一 ENU↔map；目标、区域搜索、FCU 位姿同用刚体转换；高度以锚点为参考。 |
| 增量建图把未知区误判为自由 | WorkingMap 仅依据有效自由证据清除；对齐失败、校正跳变及弱几何帧暂停写入；磁盘 LRU 缓存；输出独立新地图。 |
| TEB 碰撞、旧速度命令 | 二值致命障碍、机器人 footprint、分段采样软优化、完整硬检查，源时间戳速度门控；不放宽碰撞标准，不刷新旧命令。 |
| 任务取消或模式切换残留 | Operator 仅管理自己启动的进程组、取消任务和定位校正、会话位置输出租约到期自动撤销；旧会话重启不沿用缓存校正。 |

## 调试命令

```bash
ros2 topic hz /robot_1/Odometry
ros2 topic hz /robot_1/imu_propagation_seed
ros2 topic hz /robot_1/lio_velocity/preview
ros2 topic echo /robot_1/lio_velocity/status
ros2 topic echo /robot_1/mavros/gp_origin
ros2 topic echo /robot_1/navigation/fusion_status
ros2 topic echo /robot_1/navigation/localization_status
ros2 topic echo /robot_1/backend_status
ros2 topic echo /robot_1/localization_correction
ros2 run tf2_ros tf2_echo robot_1/map robot_1/odom
ros2 run tf2_ros tf2_echo robot_1/odom robot_1/base_link
ros2 topic echo /robot_1/mapping/slam/incremental_mapping_status
```

建图时分别确认常驻和建图 LIO 的主题独立，退出时仅 mapping 实例退出。使用 `mapping/tf` 观察私有建图 TF，不应污染公共动态 TF。NDT 日志关注 NDT_GEOMETRY_DOWNWEIGHT、LOCALIZATION_TRACK_REJECTED、INCREMENTAL_GEOMETRY_REJECTED。

## 验收顺序与当前限制

- 编译 FAST-LIO、lio_backend、nav2_input_bridge、robot_launch、outdoor_operator 和受影响任务包；运行单元和回归测试。
- 不输出运动时，检查 FCU 原点循环、参数回读和 EKF2 实际融合；先验证固件是否支持在线改变 EKF2_EV_CTRL / EKF2_GPS_CTRL。禁止将示例位掩码当作已验证值。
- 验证外部位置坐标、杆臂和协方差，位置与速度同时发送；GPS raw fix 自动初值的天线高度与航向来源也须确认。
- 验证室内无 GPS、室外 RTK 丢失/恢复、NDT 失配、LIO 重置和飞控跳变。当前重置后阻塞会话而非自动恢复任务；恢复需要新定位会话。
- 验证两实例资源、增量地图存盘和地图一致性、私有建图 TF、任务统一入口、模拟器等价接口。
- 参数恢复仅在正常 shutdown 时尽力完成；异常退出要检查 QGC 并恢复待机融合配置。当前 MAVROS estimator_status 只能证明估计有效，不提供精确的 EV_POS 活动证据。
- 未完成实机/ROS 集成测试前保持运动权限关闭，不能宣称本开发版已验收。
