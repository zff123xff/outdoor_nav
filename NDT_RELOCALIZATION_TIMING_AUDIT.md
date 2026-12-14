# NDT 重定位链路、求解器与耗时审计

审计日期 2026-12-13。范围为当前工作树中加载已有 PCD 的在线链路，重点是实机 network_nav 的 PCD 分支。行号以本次加入诊断后的文件为准。未连接 NX，未运行硬件、下发导航任务或部署。本机数据只验证代码路径和计时口径。

## 1. 如何判断完成

**看同一节点、同一次启动、同一 request_id 的 RELOCALIZATION_COMPLETED。** 它在后端正式写入校正、清除点击约束、调用校正发布和 localized 状态发布之后产生。它不保证订阅者已经收到消息。后续正常跟踪仍可失败。

| 层次 | 实际判据 | 不能据此断言的事项 |
|---|---|---|
| PCL 数值停止 | hasConverged 为真，包括零方向、达到迭代上限 | 有足够重叠、误差小、位姿唯一 |
| 正式匹配通过 | Backend::align 检查收敛、有限 fitness 和相对本体修正上限 | 仍可能超出相对原点击的总范围，诊断 JSON 的 accepted 也早于此检查 |
| 请求正式成功 | consume 通过总范围检查并执行 B829–835 | TF 已到达、导航已激活、后续持续稳定 |
| 导航可用 | 核实本次成功对应的校正、有效且新鲜的完整 TF、地图和代价地图、生命周期及动作服务 | 仓库没有把这些条件组合成一个等待 localized 的屏障 |

默认首个点数充足的搜索帧串行执行 **75 个候选加 1 次正式 align**。没有连续成功确认，也没有重试冷却。首帧拒绝后可以自动单帧重试，搜索网格通常不会重跑。过早点击可能已被丢弃。旧代码的普通 ndt 日志限频且在点击范围检查之前，所以既可能漏报成功，也可能先显示 accepted 再拒绝。

## 2. 文件索引、启动和参数

下文用以下路径缩写。B 的行号均指同一个翻译单元。

- L 为 `src/external_pkg/slam/LIO`，B 为 `src/external_pkg/slam/LIO/lio_backend/src/backend_node.cpp`，F 为 `src/external_pkg/slam/LIO/FAST_LIO/src/laserMapping.cpp`。
- R 为 `src/robot_launch/robot_launch`，N 为 `src/navigation2`。
- P 为本机 `/usr/include/pcl-1.12/pcl/registration`，D 为 `/usr/include/pcl-1.12/pcl/registration/impl/ndt.hpp`。这些是实际编译依赖，未将其他版本的库行为当作本机行为。

启动路径为 `launch_real.sh:72–85` 全栈分支 → `src/robot_launch/launch/real.launch.py:20–34 bringup` → R/bringup/real_modes.py:86–90 → R/bringup/network_nav.py:37–89,101–115,154–175 的 _compose。auto 有 PCD 时优先 PCD，否则走 grid。PCD 分支启动 L/lio_backend/launch/slam.launch.py:45–95,130–150，mode=localization，使用安装空间的 config/backend.yaml，后置字典覆盖模式、地图、时钟、帧、话题、诊断等，不覆盖下表 NDT 数值。network_nav 未指定 backend_config。本机 install/lio_backend/share/lio_backend/config/backend.yaml 与源码一致。单独 backend.launch.py:24–43 也默认用此配置。R/bringup/lidar_mapping.py:69–88 可带旧图以 mapping 模式走相同 online 匹配，但另有关键帧和保存开销。新建图、AMCL、GPS 不适用本模型。

| 参数 | C++ 默认或固定值 | backend.yaml 行号和值 | 上述启动最终值 |
|---|---|---|---|
| registration_source_voxel_size / registration_target_voxel_size | B236–238 继承 voxel_size 0.3 m | 4–5 各 0.10 | 各 0.10 m |
| ndt_resolution | B251 1.0 | 未给 | 1.0 m |
| step_size / transformation_epsilon / maximum_iterations | B941–945 固定 0.1 / 0.01 / 35 | 无 | 同左 |
| 旋转 epsilon / outlier_ratio | P/registration.h:120 和 D50–51 | 无 | 0 / 0.55 |
| num_threads | B927–950 未设，无此参数 | 无 | 本机模板串行，不等于执行器线程数 |
| localization_radius | B273 20 | 24 为 20 | XYZ 各 ±20 m 的立方体 |
| initial_pose_search_xy / step | B274–275 为 2 / 1 | 27–28 同左 | 2 / 1 m |
| initial_pose_search_yaw_deg / yaw_step_deg | B276–277 各 15 | 29–30 同左 | 各 15° |
| max_fitness | B223 1.5 | 19 为 2.0 | 2.0 m² |
| max_alignment_translation / angle | B224–225 为 2 / 0.6 | 20–21 同左 | 2 m / 0.6 rad，约 34.38° |
| ndt_overlap_distance | B248 两倍 legacy | 16 为 0.20 | 0.20 m，仅诊断 |
| diagnostics_enabled / performance_statistics_enabled | B210,257–269 均 false | 后者 33–34 为 false，周期 5 s | 默认均关闭，launch 可选诊断 |

backend_nx_test.yaml:5 的源叶宽是 0.15 m，不能由文件名推定实机启用了它。B204–283 在构造时读取主要数值，并无在线自动刷新这些成员的机制。NX 进程的实际启动命令、覆盖、版本和参数未取得。

本机 CMakeCache、compile_commands.json、编译依赖 .o.d 指向系统 PCL 1.12 头文件，pcl_config.h 的版本为 **1.12.1**。pkg-config 单独报告 1.13.1，与构建证据不一致。nm -C 在节点中找到 PointXYZI NDT 的 computeTransformation 实例，ldd 显示 pcl_filters/search/kdtree/common/io 等 1.12 及 /opt/ros/humble 的 rclcpp，未单独列出 pcl_registration。模板编入可执行文件。B927 使用 pcl::NormalDistributionsTransform，并非 ndt_omp。Release 为 -O3 -DNDEBUG，D115–174、199–229、414–450 及 B982–1036 无并行循环。

## 3. 调用链、时序与坐标

1. B204–325 构造，load_map B1179–1262 在 spin 前或 reload_map B1263–1268 时校验 metadata、加载 PCD、要求滤波前后至少 100 点。允许 gravity_aligned_odom_origin 和 gravity_aligned_base_origin_v1。按 frame 最后一级检查 map 和点云来源 imu_link，旧元数据缺失时按代码警告或拒绝，无隐式坐标变换。定位时 registration_map 与滤后 target 共享，续建图才复制。配置了无效路径会启动失败，重载失败会清空目标并进入 waiting_map。
2. `src/external_pkg/map_editor/src/ros_map_bridge.cpp:129,185–205,367–369` 的 publishInitialPose 发布命名空间内 initialpose，位置 XYZ 和 yaw，frame 为相应 map。返回 true 仅表示已发布。B298–301 深度 10 的订阅调用 on_initial B1147–1178。没有业务请求队列。B53–60 检查四元数模长至少 0.5、有限平移并归一化。忽略 covariance，未按点击 stamp 插值或检查最新里程计年龄。
3. B465–485 ensure_sensor_transforms 从本机静态 TF 获取并缓存 base←imu 与 imu←lidar。R/bringup/nav2.py:164–188 的 _lidar_transform 和 slam.launch.py:58–77 使用同一个 R/bringup/tf_extrinsics.py:62–84 read_mounts，后者将 LiDAR←IMU 求逆给 FAST-LIO，在线外参估计关。传感器原点不作为第二次点云倾角补偿。
4. 记 T_AB 把 B 系点变到 A 系，M/O/B/I 分别为 map、odom、base_link、imu_link，E=T_BI。点击给 T_MB_click。用最新到达的 T_OI 得 T_OB=T_OI E⁻¹，**立即写先验** C=T_MB_click T_OB⁻¹，保存点击、置 search_pending 并发 initialpose_received。此处没有立即广播 TF。点击时与实际里程计不同时，运动或积压会改变初值。
5. F961–1027 sync_packages 以点时间上界或回退规则计算扫描末时刻，等 IMU 覆盖。F2318–2319 及 FAST_LIO/config/mid360.yaml:31 的 0.5 s 是 MID360 缺末端覆盖时丢单帧的等待阈值，不能界定整个请求。F2513–2514,2760–2781,2850,3146–3158 的 timer_callback 驱动 IMU 处理和输出。publish_odometry F1929–1935 发 odom→imu_link，publish_frame_body F1847–1863 用 RGBpointBodyLidarToIMU F631 将 feats_undistort 转入 IMU，两者 stamp 均来自 lidar_end_time。
6. B284–288,535–539,649–680 的 on_odom / on_cloud 用 SensorDataQoS，按 sec×10⁹+nanosec **精确配对**，任一后到触发 consume。无近似同步、插值、要求晚于点击的检查或点击时清队列。相同键覆盖，各表超 40 删最小时间键，无按墙钟淘汰。odom 先校验父子帧和位姿。consume B680–724 持 state_mutex_，取出并删除配对，检查 IMU 帧与静态 TF，已有目标且无 C 则 waiting_initialpose。已有 C 先以本帧 stamp 发布一次 C。
7. B723–780 pcl::fromROSMsg，原始少于 30 点返回，downsample B79–84 用独立源叶宽。以同一帧 raw=T_OI(t) 得 prior=C raw，center=C raw E⁻¹。CropBox 围绕 center，逐帧过滤全图索引。索引相同复用，否则 copyPointCloud 并清 matcher。B934–956 matcher 首用建立协方差网格和 fitness 树并强制复用，P/ndt.h:105–108,252–259。搜索候选不重新裁图。先验移动跨边界可能让下一帧重建。
8. B781–804 清 search_pending，search_initial_pose B964–1036 对每个本体候选左乘地图 Z 轴偏航、加 XY 平移，再右乘 E 作为 T_MI 初值。对收敛候选求 fitness，严格小于当前最佳值才替换，初始上界 1e9，不提前退出。只有全场最优过 fitness 且通过点击范围才更新 C=T_MI_best raw⁻¹ 和 prior。越界未回退到次优。候选选择未套正式相对修正门限。
9. B805–835 调用 align B1038–1146，传入绝对 T_MI 初值，输出绝对 T_MI_match，未再叠加初值。B1076–1084 以 D=(prior E⁻¹)⁻¹(T_MI_match E⁻¹) 检查三维平移模和 SO(3) 整角。B914–926 再检查当前匹配本体相对原点击的 XY 欧氏距离 ≤2 m、归一化 yaw 差绝对值 ≤15°。第二关不单独检查 Z、roll、pitch。B829–835 写 C=T_MI_match raw⁻¹，清点击，publish_map_to_odom B486–514，publish_status B342–344 发 localized，再记录完成。正式修正仅影响全局边。
10. R/map_to_odom_tf.py:21–36 的 on_correction 校验帧后立即 sendTransform，0.1 s 定时器只用于可选身份变换，PCD 分支关闭。N/nav2_input_bridge/src/input_bridge_node.cpp:449,531–539,602 的 onOdom 独立发布连续 T_OB。N/nav2_costmap_2d/src/costmap_2d_ros.cpp:274–310,554–581 激活时以 2 Hz 检查 TF 并等待初始化。N/nav2_net_system/src/net_navigator.cpp:275,423–430,521,627–642 检查动作可用性并通过 getRobotPose 查最新 TF。network_nav.py:163–168 自动激活且 require_localization_state=False。仓库内未发现导航订阅 backend_status 的门控。不能给每次重定位固定加 0.5 s，也没有证据证明先前失败的任务会自动重启。

不同设备只要各自 E、FAST-LIO 外参及 TF 一致，就能复用 map 几何。外参错误会同时改变源几何、初值和带杆臂的本体增量。配对相同 stamp 不能证明物理同步。移动超过点击半径、跨机时钟错误、旧 odom 或静态 TF 在缓存后变更均需实测排除。未发现后端用最新动态 TF 替代配对 raw 或修改连续里程计。没有证据将 NX 的失败归因于外参。

## 4. 实际状态机和恢复路径

这是从成员状态和分支还原的流程，非新增业务枚举。backend_status 为 transient_local 深度 1 的最近事件，非请求结果历史。

```mermaid
flowchart TD
  M[已有地图 waiting_initialpose] --> I[initialpose 回调]
  I -->|无图、错帧、非法 pose| F[本次失败，原请求不变]
  I -->|无 odom 或静态 TF| W[waiting_odom 或 waiting_sensor_tf，丢弃点击]
  W -->|就绪后重新发送| I
  I -->|有效，替换旧请求| P[写点击先验 initialpose_received]
  P --> Q[等待可消费的同戳数据]
  Q -->|不同戳、无效帧| Q
  Q --> V[先重发 C，再转换点云]
  V -->|原始不足 30| Q
  V --> C[降采样并裁图]
  C -->|search_pending| G[清标志，点数足才跑网格]
  G -->|最佳有效且在点击范围内| U[更新中间先验]
  G -->|其余| A[正式 align 与质量检查]
  U --> A
  C -->|非搜索帧| A
  A -->|不足点或质量拒绝| R[重发当前 C，localization_rejected]
  A -->|通过| B{点击总范围通过或无点击约束}
  B -->|否| H[重发 C，localization_rejected_initialpose_range]
  R --> Q
  H --> Q
  B -->|是| S[正式写 C，清点击，发布校正和 localized]
  S -->|仅活跃请求记录一次完成| T[常规跟踪]
  T --> Q
  Q -->|新的有效点击| I
  Q -->|reload_map| L[取消请求，重载后等待地图或点击]
```

| 原因及证据 | 后续和恢复 |
|---|---|
| 没有目标、frame 不匹配、非法姿态 B1147–1178 | 此次调用直接结束，无自动重放。修正输入再发。无 odom 或无静态 TF 还会发布 waiting 状态，数据恢复也不会复活该请求。非法请求不会取消先前已接受的请求 |
| 没有配对、帧错、静态 TF 缺、原始点数不足 B649–727 | 等下一可用对。错误帧/小云可能已被消费。无配对时状态可停留在上一次事件。首次云看门狗 B544–563 每 2 s 检查，收到过云即取消；有 odom、最近间隔不超过 3 s、首个 odom 后至少 5 s 才重订阅，最多 15 次。它不能恢复持续错戳或首云之后的中断 |
| 降采样后源小于 30 或裁图少于 100 B781–785,969,1047–1052 | 首次搜索标志已经清除，网格和正式求解都可能零次调用，正式结果为空。下一对自动普通尝试。重新触发全网格需有效新点击 |
| 网格未收敛、无有限最佳值、分数过高或最佳越界 B789–804,1005–1036 | 保留点击先验，仍执行正式匹配。正方形格角可超出圆形点击上限。原日志曾在总范围检查前声称先验已更新，本轮仅调整日志，实际采用看 PRIOR_UPDATED |
| 正式未收敛、fitness 非有限或超限、三维修正过大 B1083–1084,1125–1145 | 不继承被拒的正式结果。保留当时的 C，可能是点击先验、网格先验或此前已定位校正。下一帧用 C 乘新 raw，不固定重复原始点击。拒绝不回滚到点击前 |
| 正式通过但总范围失败 B818–826,914–926 | 未提交正式结果，仍保留点击限制。点击后持续运动可能令正确的当前位姿也越界。重新点击会更新中心。未证实是特定实机故障 |
| 帧处理抛出 std::exception B909–913 | 旧代码捕获并告警，等待后续回调，不保证回滚异常前写入的成员。日志 frame_exception 对未完成阶段的点数使用 0 占位 |
| 新有效请求、reload、退出 B328,615–620,1164–1183 | 有效点击覆盖已有先验并重置搜索进度。默认回调组串行，不能中断正在运行的 align，可能排在完成之后立即再定位。重载取消当前诊断，清图和 C，现有代码未同时清 clicked/search 标志，新图须重新点击。正常析构尽力记录取消，强杀、崩溃不保证日志 |

重复点击可能反复支付网格费用。完成后下一配对仍正常匹配，可能很快把 localized 覆盖成 rejected。不存在等待第 K 帧确认或独立成功标志尚未置位的代码。存在无上限等待及拒绝循环，未从这些路径证明互斥锁死锁。B722,813–821,832 同一 stamp 可发两次不同校正，TF 消费侧如何处理重复时间需抓取验证。旧先验可能已被下游看到。

## 5. PCL 求解器专项

### 5.1 实际目标与导数

D50–65,79–86,185–230,365–410 中，令分辨率 r、离群比例 o、c1=10(1−o)、c2=o/r³、d3=−ln c2、d1=−ln(c1+c2)−d3、d2=−2 ln((−ln(c1 exp(−0.5)+c2)−d3)/d1)。对每个变换后源点，以 r 查询目标分布质心附近的有效体素。令 e=T(p)x−μ，A=Σ⁻¹，w=exp(−d2 eᵀAe/2)，Jᵢ=∂Tx/∂pᵢ，Kᵢⱼ=∂²Tx/∂pᵢ∂pⱼ，aᵢ=eᵀAJᵢ。固定本次邻域的累加式为

```text
最大化 S = Σ (−d1 w)
gᵢ      = Σ d1 d2 w aᵢ
Hᵢⱼ     = Σ d1 d2 w (JⱼᵀAJᵢ + eᵀAKᵢⱼ − d2 aᵢaⱼ)
```

同一点可贡献多个体素，d2 w 超出 [0,1] 或 NaN 时跳过。D235–254 对小于 1e−4 rad 的角度做导数三角近似。P/../filters/voxel_grid_covariance.h:200 默认每格至少 6 点，impl/voxel_grid_covariance.hpp:333–354 检查并限制特征值。裁图总点数够不保证每个源点都得到分布支持。

D88–150、P/ndt.h:194–212 将初始绝对矩阵转为平移及 XYZ 欧拉角，T=Trans·Rx·Ry·Rz。6×6 JacobiSVD 解 Hδ=−g，归一化方向后做 More–Thuente 搜索，以新的长度缩放，再做六参数向量加法。并非李代数左乘更新。D176–179 最终 trans_probability 是 S/源点数，不能直接当正确概率。

**fitness 是独立的几何误差。** P/impl/registration.hpp:134–162 重新变换全源，查目标点 1-NN，求入选平方距离平均值，无入选时返回 double 最大值。P/registration.h:459 和 B1018–1029,1073–1084 使用默认极大距离，无 0.20 m 截断。越小越好，2 m² 对应 RMS 约 1.414 m。与越大越好的 S、归一化得分、诊断 overlap 都不同。B1095–1118 仅在传入 diagnostics 时再查一次近邻计算 overlap，不参与接受。

### 5.2 外层和线搜索如何停止

| 源码 | 条件与结果 |
|---|---|
| P/impl/registration.hpp:173–214 | initCompute 失败可以在进入求解器前返回，不能用旧的迭代次数推断本轮退出。探针未命中标 unknown |
| D113–133 | Newton 方向范数为 0 立即返回 true，NaN 返回 false，都不为本步增加次数。无邻域时可出现 g=H=0 和零次更新。没有通用的 Inf 成功规则 |
| D156–174 | 先增加迭代数，达到 35 即置 true。双阈值均正时同时要求平移平方与旋转余弦达标。只有旋转启用则只测旋转，只有平移启用则只测平移。两者均禁用只剩上限或早退 |
| 当前 B941–945、P/registration.h:120 | 旋转阈值 0，实际只要求增量平移平方 ≤0.01，即模长 ≤0.1 m，或达到 35。没有 ΔS、梯度、fitness、Hessian 条件数或多帧条件 |
| D657–703 | 线搜索最小化 φ=−S，起始方向导数为 0 就返回步长 0，正时反向。初始和后续试探夹到 [0.005,0.1]。初始 interval_converged 比较严格小于 0，当前不触发 |
| D704–802 | 首次求完整导数，后续最多再试 10 次。辅助函数 ψ=φ(a)−φ(0)−10⁻⁴aφ′(0)。满足 ψ≤0 且 φ′(a)≤−0.9φ′(0)、区间闭合终止或次数耗尽均可退出。内部重试后单独重算 Hessian，返回最后试探步，不额外返回线搜索成功位 |

**为何可能只更新一次。** 有限正常方向归一化后六维步长至多 0.1，平移分量的范数也至多 0.1，恰与平方判据边界相遇。P/ndt.h:194–212 转 float，纯平移饱和时 float(0.1)² 可能略高于 double 0.01，因此不能推断永远一步。初步方向就为零时甚至不更新。达到上限依然 true，若同时满足步长则记录 limit_and_step。无目标趋稳早停，理论上可在 ΔS 很小时继续，但本机样本没有 35 步案例，不能将耗时归因于此。应逐次按 request、attempt、candidate 分组检查连续 ΔS、梯度、步长、线搜索次数和退出分布。

### 5.3 可观测性和置信度

P/ndt.h:175–185 提供最终归一化分数、实际迭代次数，P/registration.h 和 D152–154 的可视化回调不提供局部 score、g、H。D109–124 的局部量只能在计算点观测。本轮可选探针复用已有结果，未再调用配准、近邻查询或 SVD。

- supported/source_points 统计最近一次导数计算中至少有一个邻域体素的源点比例。它包含权重可能极低的点，不能当作精确内点率。应结合 B1095–1118 的近邻 overlap、有空间分布的残差和候选歧义。零支持应重点核查。
- sv_min/sv_max 仅取已求解的 H 奇异值。接近零提示弱约束；全零、米与弧度混用、杆臂和场景尺度、非正定 Hessian 都会干扰解读。绝对奇异值不能判断极值符号。最终更新后若没有下一次 SVD，svd_available=0，零占位无物理含义。
- 现有一次合格正式匹配立即提交。网格即使早有高分仍会扫完并在同一帧重配。未来若实测有误定位，可离线标注高、中、低置信度。高置信保持单帧；中间档可用不同观测帧在同一 odom 基准比较 C、独立视角和创新一致性，设置有界确认和取消策略；不可信候选拒绝。重复静止帧高度相关，几何重复区可能持续错配。增加确认不会加速当前单帧路径，需先隔离未验收先验发布，再以误接受率、漏检率、延迟分位数和跨设备数据校准。上述均未实施。

## 6. 耗时模型和性能

R/bringup/nav2.py:305–321 与 src/robot_launch/launch/hardware.launch.py:26 的驱动配置 10 Hz，FAST_LIO/config/mid360.yaml:73,89,91 标称扫描 10 Hz 并开启本体云。F2513–2514 每 10 ms 调用处理入口，不会凭空产生 100 Hz 配对。B654–680 没有后端配准定时器，实际频率由有效配对、回调服务能力和丢帧决定。

| 阶段 | 时钟与边界 | 可确定项 |
|---|---|---|
| 地图启动 L | B1179–1262 读盘和全局滤波 | 通常在点击之前，不能按请求重复相加 |
| 请求 Q、R | Q 为发布到回调排队，R 为 B1147 起至受理 | total_ms 从回调开始，只包含 R。Q 需要发布侧同钟跟踪 |
| 数据 W | 到可用对的剩余墙钟等待 | 同一键取云与 odom 到达时间的较晚者，不能各加一周期。10 Hz 理想相位 0 至约 100 ms，均匀随机相位均值约 50 ms，仅在无积压无丢帧条件下 |
| 预处理 P | B723–742 转换、VoxelGrid 和先验计算 | 每次有效帧一次，无候选级重复降采样 |
| 目标 T | B749–780,934–956 裁图、比较索引、可选复制和建树 | 每帧裁图，缓存未命中才建，重发点击本身不清缓存 |
| 网格 G | B964–1036 | 数量 (2 round(2/1)+1)²×(2 round(15/15)+1)=75。每个执行 align，收敛才评 fitness |
| 正式 A、质量 J | B1038–1146,818–828 | 足点时再 align 一次，正式即使不收敛也算 fitness，另有可选 overlap 和点击检查 |
| 确认、重试 | B812–835 | 额外确认 0 帧、冷却 0 ms。下一次仅等可用对和调度 |
| 提交 U | B828–835 | 赋值和发布调用同步计时，DDS 接收异步 |
| 恢复 D | TF adapter、TF buffer、地图及行动服务 | 无固定恢复周期，已有就绪工作可并行，未就绪时可能无上界 |

以回调开始为零，aᵢ 表示第 i 个实际可处理的配对准备时刻，含上游计算与传输。E₀=R，sᵢ=max(Eᵢ₋₁,aᵢ)+调度及锁等待，Eᵢ=sᵢ+Cᵢ。Cᵢ 包括预发布、P、T、当帧所有候选 align 与评分之和、正式 A、J、发布和其他串行成本。丢弃/跳过的帧及其调度应按实际事件计入间隙。若 E 已跨过下一可用数据到达时刻，不能再固定加 100 ms。

- **首帧成功**，后端 E₁=R+W₁+C₁，等待下界 0。足点时 C₁ 含 76 次配准，理论迭代上界 76×35=2660 次外层更新，非耗时预测。初始化加载 L 不加，用户视角还需 Q。导航可用时间取成功校正被 TF 消费和其他必要服务就绪时间的较晚者。
- **通常首帧成功**，理想均匀相位下约 R+50 ms+C₁。不存在首帧合格仍需多帧确认的分支。若未来假设需 K 帧且每帧快于周期，才会额外跨约 (K−1)×100 ms，当前 K=1。
- **两拒一成**，三个足点帧共 78 次 align。以第一对到达为原点、无调度延迟、每对间隔 100 ms 且未丢弃时，E₃=R+W₁+max(max(C₁,100 ms)+C₂,200 ms)+C₃。若首帧慢可消化积压，若 DDS 丢帧必须换成实际 aᵢ。三个独立点击若各跑满搜索则为 228 次，而非 78 次。
- **连续失败**，n 个足点帧正常为 75+n 次，n 没有上限。首个搜索帧点数不足时可能消耗搜索标志但不产生任何 align。
- **缺数据**，点击时尚无 odom 或安装 TF 会结束本次请求，不能计算自动恢复时间。点击受理后若无配对，或持续少点/错帧，等待可无限长。40 项缓存约等于 10 Hz 单侧流 4 秒样本容量，不是 4 秒超时。看门狗、FAST-LIO 单帧丢弃、2 s 普通日志限频及 3 s 越界警告都不是重试定时器。

### 单次计算和并发

记源点数 S、滤后全图 M、局部目标 T、分布数 V、每点平均邻域 k。CropBox 需要访问全图，缓存命中仍有索引比较。未命中还有局部点复制、统计协方差、分布索引与目标近邻树。B934–956 一次缓存构建供所有候选和正式匹配共用。定位不每次复制整张地图，续建图的增量改变会使缓存无效。

P/impl/registration.hpp:173–214 的 align 准备输出并初始化变换，D88–113 初次变换和求导。每次导数评估在 D199–229 做约 S 次半径查询，按邻域累积 6 维梯度、6×6 Hessian，常见树查询成本约 S(log V+k)，受分布影响，非最坏保证。每轮另有小矩阵 SVD、0 到 11 次试探变换和求导，内部重试还可能增加一次 Hessian 扫描。每个 fitness 另有全源变换及约 S 次目标点树查询。每轮数值更新耗时不恒定。NDT 输出云和评分的重复变换、近邻访问均可从上述实现确认。现有 overlap 开关另有代价，新增迭代探针不重复这些搜索。

B284–318,683,1156,1966 的两线程执行器下，点击、云、odom、reload 和定时器在默认互斥组，consume 在 state_mutex_ 内同步跑完搜索。另一执行器线程不能并行跑这些回调。保存服务独立组，B1492–1501,1704–1714 取快照和提交时用锁，重计算阶段解锁，generation 防止覆盖其间的新校正。传感器和 FAST-LIO 仍可在其他进程继续运行，后端却可能积压或丢样。实际锁等待、CPU 降频、缓存和内存带宽、DDS 开销以及 NX 上哪个阶段占主导均未实测。

## 7. 本次诊断与复现

改动仅在 L/lio_backend/src/backend_node.cpp、同包 CMakeLists.txt:22–36、新增 tools/instrument_ndt.py、tests/check_ndt_relocalization.py 和本报告。保留原工作树其他改动。没有更改求解参数、接受条件、业务状态、传感器流程、TF 或公开消息。

- B314–318,328–336,568–648,1147–1179 使用 steady_clock，request_id 从每个节点进程的回调入口递增，attempt_id 按进入裁图的帧递增，点数不足可能没有真正调用。传感器 stamp 仍为原始时间。REQUESTED、INITIALIZED、WAITING_DATA、NDT_STARTED、PRIOR_UPDATED、MATCH_ACCEPTED/REJECTED、COMPLETED、FAILED、CANCELLED 均以前缀 RELOCALIZATION_ 输出。无确认状态，因此没有虚构等待确认事件。完成行合并提交结果。
- 等待日志按 5 s 墙钟定时器与最近日志间隔限频，首次重复可能接近 10 s，长回调还会延后。重复同原因拒绝默认限频，计数和累计时间不丢；DEBUG 或 diagnostics_enabled 可看每次。普通版 DEBUG 还包含 CROP_READY、GRID 和 FINAL_ALIGN_STARTED。需要逐尝试数据可优先用 DEBUG，避免启用已有 overlap 的额外搜索。
- request_ms 是受理时间，data_wait_ms 是受理或上次拒绝记录结束到下一有效预处理起点的间隙之和，含等待、调度、预发布和被跳过的帧，不能当作纯 DDS 或纯 IMU 等待。preprocess_ms、target_prepare_ms 在单帧为本帧，在完成行为累计。grid_ndt_ms 仅网格求解，ndt_ms 仅正式 align，ndt_total_ms 为两类累计。quality_ms 包括网格评分和正式评分、相对检查及可选 overlap，不含所有外层检查。commit_ms 含两次发布调用。总时间还包含日志和未单列的代码，禁止将嵌套统计重复相加。正常跟踪不继续累计已完成请求。
- 迭代版限于核对过的 D 文件 SHA-256 `c49cd0c1f7a71dbd32ee69bc212089811c42baa3dd39aca5dd81f64614752e84`。CMake 默认关闭。工具只在构建目录生成插入观测语句的模板副本，保留原始计算和许可，散列不符拒绝诊断构建。常规构建不需要该副本。只对 lio_backend_node 生效，不修改系统头文件、安装空间或其他包。
- tools/instrument_ndt.py:20–86 与 B584–607,994–1005,1059–1069 使用线程局部固定 36 行，初值行 0 的变化量为占位 0。每次 align 后以 DEBUG 输出 ITERATION 和 EXIT，candidate_id=0 是正式匹配，1–75 为网格，count_for_reason 为请求内累计。旋转增量是 PCL 增量矩阵由 trace 求得的整角，受 float 舍入，非两次绝对姿态直接相减。line_exit 区分初始、零斜率、区间结束、达到试探上限或满足条件，若同时满足按区间、次数、条件顺序标记。外层同时触发上限和步长单列。异常中止无法保证有完整退出记录。调试版收集和输出有额外成本，不能拿 DEBUG 时间代替生产基线。

本机独立构建和合成验证命令如下。域号仅为本机隔离测试所选，测试脚本自建临时 PCD、静态安装关系和传感器消息。不要在真实机器人域中运行。

```bash
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
pkg=src/external_pkg/slam/LIO/lio_backend
cmake -S "$pkg" -B /tmp/ndt.audit.build -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build /tmp/ndt.audit.build --target lio_backend_node
cmake -S "$pkg" -B /tmp/ndt.iter.build -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DLIO_NDT_ITERATION_TRACE=ON
cmake --build /tmp/ndt.iter.build --target lio_backend_node
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
export LIO_BACKEND_BINARY=/tmp/ndt.audit.build/lio_backend_node
ROS_DOMAIN_ID=178 LIO_CHECK_STATS=1 timeout 110s python3 tests/check_lio_backend_runtime.py
ROS_DOMAIN_ID=179 timeout 55s python3 tests/check_ndt_relocalization.py
ROS_DOMAIN_ID=180 LIO_BACKEND_BINARY=/tmp/ndt.iter.build/lio_backend_node LIO_CHECK_ITERATIONS=1 timeout 55s python3 tests/check_ndt_relocalization.py
```

## 8. 验证与局限

本机 x86_64、ROS 2 Humble，构建时 underlay 为 /opt/ros/humble，测试时加载本地 overlay 供已有适配器使用。两种 Release 构建通过，.o.d 分别指向系统和构建目录中的 ndt.hpp。UDP 回环绑定成功。测试等待 ROS 端点并实际收到状态、校正及保存响应。专项初次测试观察到静态 TF 发现晚于数据配对，已让测试等待节点确实读到安装关系，未改生产逻辑。

- 现有 check_lio_backend_runtime.py 开启 LIO_CHECK_STATS 通过。覆盖优化保存、异设备非零安装、不同 namespace、三帧定位加首次搜索只建一次目标、后续坏云保持最后校正。这套测试有专用参数，不能用于默认网格耗时估算。
- 新专项两种构建均通过。715 个源点、715 个局部目标点，直接加载 backend.yaml。请求 1 缺 odom 失败，请求 2 被请求 3 替代。错开 1 s 的孤立消息保持待配对，等待日志后再喂有效对。请求 3 两帧源沿 X 偏移 100 m，正式收敛为真、迭代 0、fitness 约 9750.20448 被拒；第三帧恢复，完成一次。再喂正常帧不重复完成。请求 4 新点击首帧成功。两个构建正式结果的打印分数、接受顺序一致。
- 最后一次常规构建单次观测如下，单位 ms。刻意等待错戳诊断的时间不是自动重试延迟。请求 4 复用目标缓存。数据规模、CPU、调度、日志与 NX 不同，不能外推。

| 请求 | 尝试 / align | 总计 | 数据间隙 | 预处理 | 目标 | align 累计 | 质量 | 提交 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 3 | 3 / 78 | 10097.591 | 10028.789 | 0.217 | 0.244 | 37.625 | 30.331 | 0.021 |
| 4 | 1 / 76 | 151.749 | 0.969 | 0.032 | 0.003 | 119.556 | 30.954 | 0.040 |

请求 4 网格 align 合计 117.346 ms，正式一次 2.210 ms。本例主要成本是网格。迭代版 154 次退出中 zero_direction 77、small_step 77，无上限退出。请求 3 第三帧正式 S 从 1312.575724 至 1312.569951，梯度范数从 23.1363 至 27.6523，支持 715/715，起点 H 奇异值最大约 135420、最小约 1710。一次外层更新内做了 11 次导数评估，line_exit=trial_limit，平移约 0.005 m，fitness 约 0.000025 m²。可见线搜索耗尽、目标略降和后端通过能够同时发生。

未做真实数据回放、NX 性能测试、完整 Nav2 恢复、强杀、每种异常和上限退出注入、录包时钟校准或长时间压力测试。测试没有证明合成对称几何下的位姿具有唯一性。未改参数制造某一种退出。尚无真实掉帧率和误定位率。

## 9. 后续优先级与 NX 方案

| 顺序 | 建议与证据 | 可能收益 / 风险 |
|---|---|---|
| 1 | 根据请求终态区分等待、丢弃和覆盖，在 UI 展示是否已受理、避免重复排队，B1147–1178 | 减少人为重复网格和误判，低至中风险 |
| 2 | 先评审将待验收先验与正式校正隔离，明确同戳发布、状态与导航门控，B722,796–798,813–835 | 避免未验收先验流入导航，正确性优先，涉及启动 TF 可用性，风险高 |
| 3 | 对回放数据比较候选排序、粗到细和有置信依据的提前停止，保留原全搜索对照，B982–1036 | 直接针对重复计算，潜在大收益，有漏掉更优解风险 |
| 4 | 若全图扫描或重建显著，验证等价空间索引、目标复用和锁持有范围，B683,749–780,934–956 | 依地图和运动而定，须保持边界点、顺序、线程安全，风险中高 |
| 5 | 仅在统计证明误接受或弱约束后评估自适应确认、求解停止条件。先处理版本差异和单位，见第 5 节 | 可靠性可能提高，增加等待或改变收敛域，风险高 |

NX 后续验证需单独安排，本轮未远程执行。

1. 留存设备型号、功耗模式、CPU 频率与温度、进程启动命令、二进制哈希、CMakeCache、编译依赖、PCL 模板散列、ldd 和进程 maps。核对节点 namespace、参数 dump、启动 settings、实际配置文件及覆盖、地图版本和两套设备安装外参。散列不同先复核相应 PCL 源码。
2. 在获准的测试环境记录相应 namespace 下 initialpose、Odometry、cloud_registered_body、backend_status、map_to_odom、TF/静态 TF、原始 LiDAR/IMU、FAST-LIO 同步与丢帧统计、地图及导航生命周期和动作可用时间。记录发布与接收的单调时刻，跨机校准时钟。不要把 ROS stamp 差当 CPU 时间。
3. 固定地图和输入回放，分别覆盖冷/热目标、静止/运动、轻微和大偏差、重复结构、低重叠、不同安装、错戳断流、重复点击。各组建议至少 30 个独立请求，分布不足时增加样本。先跑普通版，再在隔离短片段开启 DEBUG 迭代版。不要为诊断同时开启无关高带宽输出。
4. 按进程、请求、尝试、候选聚合 p50/p95/p99、首帧成功率、按原因拒绝率、取消和未完成数、零方向与上限比例、ΔS/步长/梯度、支持率与谱、目标重建次数、队列峰值和淘汰量。对齐每核负载、内存、温度、降频、DDS 丢帧和成功校正到下游 TF 的延迟。分别报告所有请求和成功子集，未完成请求保留观测时长，避免只看成功样本。
