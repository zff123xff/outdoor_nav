# LIO Backend 点云链路审计与复验

审计基线为本次修改前的工作区文件，包含当时未提交的修改。以下旧行号对应该快照，源码位于 `src/external_pkg/slam/LIO/lio_backend/src/backend_node.cpp`。未更改 FAST-LIO、TF 主树、外参、NDT 模型及接受条件、Ceres 约束或静态判定阈值。

## 旧链路与参数迁移

| 原位置 | 原行为及频率 | 现在的参数或实现 |
|---|---|---|
| config/backend.yaml:3，230，243–245，1473 | 两个 launch 均加载 0.10 m，裸节点默认 0.30 m，旧值控制整个后端 | 构造时解析来源，旧值仅作缺省值 |
| 78，531–583 | 按纳秒精确配对，校验 IMU frame、TF、初始位姿和至少 30 个点，PCL VoxelGrid 每个有效帧执行一次 | registration_source_voxel_size，XYZ 等边叶宽，单位 m |
| 585–641，733–781 | 初始搜索、常规 NDT 共用已过滤 body，分别建 NDT。每帧裁剪 map 系目标并重建分布 | 当前帧过滤与 ndt_resolution 独立。缓存裁剪索引、目标、分布、搜索树 |
| 642–693 | 仅 mapping 按距离或角度选帧，直接保存同一份 body | keyframe_voxel_size，来自原始去畸变输入，单位 m。当前只在内存保存点云 |
| 694–700 | 只有带旧图的 mapping 追加关键帧，变换同一 body 到 map，每 10 个关键帧重新过滤整个增量目标 | incremental_map_voxel_size 同时用于追加输入和原有周期维护，单位 m。周期维护也会粗化其中的旧图部分 |
| 808–823 | 诊断开启才计算 overlap，每次另建树 | ndt_overlap_distance，单位 m，复用目标搜索树，仅诊断 |
| 926–930，953–963 | 启动或定位 reload 时过滤 PCD，目标深拷贝一份，原目标兼作旧静态几何 | registration_target_voxel_size 处理 NDT 目标。额外的 prior_geometry_voxel_size 仅用于续建旧图，单位 m。相等时复用，定位模式无增量副本 |
| 940–942，974，985 | 以 floor(p / s) 给旧图、命中、射线采样点分配 map 体素 | evidenceVoxel 使用 evidence_voxel_size，单位 m |
| 964–999 | 遍历存储 body，步长 0.5s，末端保护 1.5s | raycast_source_voxel_size 单位 m，ray_step_ratio 和 ray_endpoint_margin_ratio 无量纲 |
| 1040–1104 | 每个保留证据体素输出一个旧点或新点质心 | 用保留标记筛选第二遍投影，output_map_voxel_size 独立聚合 XYZ 和 intensity，单位 m |
| 1156–1163 | 每个候选重复变换参考帧前后各至多 5 帧并滤波，源为候选关键帧 | loop_closure_voxel_size 单位 m，每个参考帧按需建一次子图及 NDT。源保留关键帧密度 |
| 1271–1328，1346，1379 | 服务触发，优化位姿重投影，诊断 voxel_size_m，直接写二进制 PCD | 旧诊断字段表示证据边长，另报证据、射线与输出边长。保存时无第三次滤波 |

旧版额外复制来自点云入队、出队及定位模式下复制目标。现在移动消息，定位时共享不可变目标。旧版同一帧在 IMU 系过滤、局部子图在 map 系过滤、最终跨帧聚合的坐标和目的不同。兼容配置保留各自顺序，未对射线重复执行 VoxelGrid。

## 运行时数据流

```text
Odometry + cloud_registered_body (imu_link，同一采样时间)
  ├─ 当前帧过滤 → 初始搜索及 NDT → 通过后更新 map → odom
  │                ↑ map 系裁剪目标 ← PCD 过滤 + 续建的增量
  ├─ mapping 选中后 → 独立关键帧过滤 → 只读 IMU 点云 + raw/optimized 位姿
  └─ 续建入帧 → 独立增量过滤 → T_map_imu 投影 → 追加/每十帧合并
保存服务快照
  ├─ 历史关键帧 → 回环子图 + 候选源 → NDT 边 → Ceres → 优化历史位姿
  ├─ 第一遍投影 + 旧 PCD 先验 → hit/free → 判定
  └─ 第二遍投影 + 旧 PCD 几何 → 查判定 → 输出体素 XYZ/I 均值 → optimized_map.pcd
```

- 新建图没有目标，也不维护增量地图。基准相同叶宽时保留每帧一次输入滤波并共享结果。不同叶宽且无目标时跳过无用的源过滤，仅入帧后生成存储点云。
- 续建图需要初始位姿，配准拒绝会提前返回。存储与增量分支可以复用相同叶宽的结果，不串联粗细过滤。定位模式不插帧、不优化保存。无地图的定位等待加载，未配置路径无法获得目标。后端仅接受 mapping 和 localization，GPS、AMCL、独立二维栅格不通过这些开关改变自身算法。
- 每帧仍在原预测中心执行 CropBox。仅在底图未变且裁剪索引序列完全相等时复用目标，追加、周期过滤、重新加载均使缓存失效。初始搜索与随后配准共享缓存。PCL 原来延迟到第一次 align 创建的目标搜索树现在计入建树耗时。裁剪范围和 NDT 分布分辨率未变。
- 保存使用双线程 executor，在线回调组串行，独立互斥保存组一次处理一个请求。短暂锁定共享状态复制位姿、只读云指针、栅格引用和计数。回环、求解、体素、文件 I/O 均在锁外。提交历史位姿时若已有新初始位姿或新 NDT 校正则保留在线校正，否则同步期间新增帧的位姿。新帧不进入本次快照。快照与提交仍有 O(帧数) 开销，CPU、内存、磁盘竞争依然存在。
- 仍保存到 output_dir/map_<时间戳>/optimized_map.pcd 及 metadata.txt。frame 为 map，关键帧位姿语义为 imu_link，保留历史坐标约定。static_voxels 仍为 PCD 点数。完整导出中的二维图是实时栅格快照，未进行图优化重投影。pcd_only 仅输出 PCD、元数据以及按需诊断。

## 配置与证据边界

两个 launch 支持 backend_config 指定整份 YAML，默认 config/backend.yaml。用旧文件时应替换整份文件，若叠加在已有显式新键上，显式新键优先。未提供的新叶宽继承 voxel_size，裸节点旧值默认 0.30 m。缺少 overlap 时取旧值两倍，与新源叶宽无关。基准 YAML 显式指定 0.10 m 和 0.20 m。启动日志标记 explicit、default、voxel_size 或 2*voxel_size，改动需重启。

叶宽、NDT 分辨率、阈值距离与比例须有限、正且可由正常 float 表示。ray_max_length 默认 30 m，必须大于证据边长，且留出至少一次有效采样，步长不能小到无法推进。以前能启动但完全不能产生自由采样的短射程配置现在会被拒绝。极小步长即使合法也可能极慢。

在 map 系用 T_map_imu 乘存储点得到端点，乘静态 IMU 系 LiDAR 原点得到该帧近似发射原点。没有逐点原点轨迹。每个有限存储点都计入命中。射线叶宽不大于存储叶宽时直接复用所有存储端点，更粗时每个 IMU 采样格选第一个存储点，保持原顺序。它可能已经是 PCL 质心，不等于原始真实回波，未再对多个表面求均值。步长和末端保护分别是证据边长乘两个比例。只对已存在的体素累计穿越，保持原先顺序依赖。按帧去重，命中覆盖同帧自由证据。减少射线可能减少自由覆盖，降低旧障碍清除率或增大新障碍保留率。

默认新体素至少命中 3 帧且 hit ≥ 2 × free。旧体素需 free ≥ 5、free > 2 × hit 且自身及 26 邻域都没有至少两次命中的体素才能清除。保留旧体素优先使用旧几何。输出比证据细时，同格内通过新静态判定的关键帧点也可参与细格聚合。粗证据无法区分同格内的动静物体。输出叶宽不保证精度，无法恢复已丢失的细节。哈希容器改变点顺序，比较时应按 XYZI 排序，不能要求文件逐字节相同。


## 统计口径与日志

`performance_statistics_enabled` 默认 false，NX 实验文件为 true。`performance_statistics_period_s` 默认 5 秒，允许 0.1 至 86400 秒。正常统计按阶段聚合，不启用逐帧诊断。overlap 仍仅在 diagnostics_enabled 时执行。未执行的阶段没有行。单调时钟测墙钟耗时，n、平均、最大、累计和 in/out/work 为本周期完成的样本统计，P95 为本周期最近最多 2048 条的最近秩。正在运行的长任务在结束周期计入。阶段跨窗口时父子行可能分开。

| 阶段 | in / out / work | 包含关系 |
|---|---|---|
| online.frame | 配对处理总耗时 | 包含等待状态锁、转换、在线各子阶段及发布。paired_hz 按实际统计间隔算 |
| online.stamp_age_at_pair | ROS 当前时间减传感器时间，单位 ms | 仅描述配对时消息年龄，跨设备需同步时钟，可为负，不能加到执行耗时 |
| online.input_filter，online.keyframe | 原始点数 / 结果点数 | 同宽复用时滤波耗时归 input_filter，独立存储过滤归 keyframe |
| load.target_filter，online.crop，online.incremental | 前 / 后点数 | 文件读取独立于过滤。增量含必要的分支过滤、投影、合并 |
| online.ndt_target，save.ndt_target | 目标点数，n 为实际构建次数 | 含分布与搜索树构建，裁剪另计 |
| online.search_align，online.ndt_align，save.ndt_align | 源点数 / 0 / 总迭代数 | 每次 PCL align 单独计，fitness 归父阶段 |
| online.overlap，save.overlap | 源点数 / 重叠点数 / 实际查询次数 | 复用只读搜索树 |
| save.total，save.loop，save.ceres | loop 为帧数 / 接受边 / 候选尝试，ceres 为帧数 | 保存总计包括回环及其 NDT 子项、求解、重建和写盘 |
| save.evidence，save.ray_traversal | 端点 / 证据体素，射线为有效射线 / 去重穿越格数（尚未排除同帧命中）/ 真实步数 | 证据含射线遍历、采样、判定及可选 CSV。射线耗时按关键帧合计后入样 |
| save.geometry，save.pcd | 几何遍历点数 / 输出点数，写盘为点数 / 文件字节 | 输出包含第二遍投影、筛选、质心。写盘仅含 PCD 和可选大小查询 |

pending_odom、pending_cloud 是精确配对缓存的当前深度，pending_peak 是二者合计的峰值，evicted 是超限淘汰量。各缓存最多 40 条，按最早时间戳淘汰。它们无法观测 DDS 内部队列或 IMU 丢包。不要相加各阶段的 sum_ms。在线和保存可以同时执行。

以下摘自本机 x86_64 合成并发测试，采样周期 0.5 秒，特意将 ray_step_ratio 调为 0.05 来延长保存。单次样本不能用于估算 NX 性能。

```text
perf save.evidence n=1 avg_ms=376.013 p95_ms=376.013 max_ms=376.013 sum_ms=376.013 in=6912 out=2304 work=0
perf save.geometry n=1 avg_ms=0.661 p95_ms=0.661 max_ms=0.661 sum_ms=0.661 in=6912 out=2304 work=0
perf save.pcd n=1 avg_ms=0.176 p95_ms=0.176 max_ms=0.176 sum_ms=0.176 in=2304 out=37050 work=0
perf save.total n=1 avg_ms=377.747 p95_ms=377.747 max_ms=377.747 sum_ms=377.747 in=0 out=0 work=0
```

## 验收记录

构建使用 Humble underlay、系统 PCL 1.12、Release、工作区 symlink install。检查 CMakeCache、compile_commands、动态链接库和两个 launch 的 --show-args。旧程序由改动前工作区复制到临时目录独立编译。新的可执行文件来自 install/lio_backend/lib/lio_backend/lio_backend_node。

| 验证 | 结果 |
|---|---|
| tests/test_backend_parameters.py | 3 组通过，包括仅旧 YAML、混配、零值、负值、非有限值、射线范围及统计周期拒绝 |
| tests/check_backend_resolution.py | 三帧、非零外参及倾斜位姿。旧 10 cm 和新版基准均为 401 个证据格、400 点，完整 CSV（含拒绝集合、hit/free 帧）、排序 XYZI、旧 metadata 字段一致，排除动态生成的 map_id |
| 同一测试触发回环 | 合成测试将最小帧间隔设为 2，两版都接受 1 条回环，601 个证据格、200 点，证据及 XYZI 一致。与无回环的差异说明该平面场景不能作为回环质量保证 |
| 同一测试改变分支 | 仅源改为 80 cm 时新建图结果不变。仅加粗射线时 hit 不变，free 帧集合不扩大。30 cm 证据及射线、10 cm 输出为 101 格、400 点，单改输出 30 cm 后同一证据产生 100 点。NX 参考配置也为 101 格、400 点。pcd_only 与完整导出的 PCD 一致 |
| tests/check_lio_backend_runtime.py | 旧图清除、邻域保护、瞬态剔除、跨设备外参、跨 namespace、唯一 TF 发布者和失败保持通过。LIO_CHECK_STATS=1 验证初始搜索及 3 次扫描仅创建 1 个目标。LIO_CHECK_BRANCHES=1 续建时 40 cm 源 2189–2214 点，30 cm 存储 2356–2363 点 |
| tests/check_new_map_origin.py | 水平、坡面、重力轴、图锚点、栅格原点、PCD 和坐标元数据通过 |
| tests/check_backend_save_statistics.py | 保存 3 帧期间第 4 帧成功入库，当前文件仍为 3 帧。验证阶段日志、遍历步数及实际文件字节 |

复验时在已加载 ROS 和工作区的 shell 设置 LIO_BACKEND_BINARY 为待测可执行文件。check_backend_resolution.py 设置 LIO_BASELINE_BINARY 为旧程序才进行跨版本对照，未设置时仅比较同程序的旧参数模式。其他脚本用 python3 直接执行。测试应运行在没有其他机器人同名话题或服务的环境。参数测试已隔离在专用命名空间，避免同名服务竞争。

分支测试暴露了原测试直接对未归一化四元数求点积的问题。两次分量完全相同但自点积 0.9999999762409529。测试额外要求分量相同，再以归一化点积应用原阈值。生产 TF 和配准模型没有改动。

## NX 对照计划与风险

1. 固定传感器记录、回放速率、时钟、DDS、功耗模式及散热。先记录原配置和仅开启统计的开销，再逐项改变一个叶宽。基准与实验都使用 5 秒窗口，保持诊断开关一致。
2. 新建图、续建图、稳定定位及 initialpose 搜索分开记录。对齐 IMU 原始时间间隔、接收时间、丢帧、CPU 各核、RSS、温度、带宽、配对缓存与 online.frame P95。固定目标、移动裁剪边界分别观察 ndt_target 次数和 align 迭代数。
3. 单独触发优化保存，比较 save.loop、射线步数、两遍重建、峰值内存和同时在线的延迟。对比同一组标记墙面、细杆、动态行人、旧障碍消失及遮挡的静态保留率、误删率、距离残差和定位拒绝率。保留原始记录和每次生效参数。
4. profile 可通过 backend_config 指向 config/backend_nx_test.yaml，回退指向 config/backend.yaml。参考文件是多变量组合，不能单独用于因果归因。静态证据和射线只在服务保存时执行，常规定位期间不能据此归因。未修改 FAST-LIO 保护阈值。

尚未进行 NX 实机、真实 IMU 时间断层复现、长时压力、真实地图质量或全系统回归。首次 25600 点合成消息测试未收到首帧校正，未确定传输原因。并发测试改用 2304 点和更密集射线步进，验证范围仅覆盖保存并发，不能据此确认大消息可靠性。长任务仍需监测历史关键帧及证据表的内存，开启诊断还会生成逐体素帧索引和 CSV。

大消息补充对照使用相同 Fast DDS UDP 配置和同一合成场景。新旧各一次 25600 点试验都收到了 Odometry，未进入首帧 cloud 回调，期间 /proc/net/snmp 中 UDP RcvbufErrors 各增加 3。各自改为 6400 点后三帧全部配对且保存成功，计数增量为 0。这将本机现象定位到降采样之前，提示 UDP 接收缓冲压力。该计数属于整个网络命名空间，不能直接归到特定套接字，也不能推断 NX IMU 异常原因。未更改 DDS 或内核配置。
