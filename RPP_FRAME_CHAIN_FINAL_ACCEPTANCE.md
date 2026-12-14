# RPP 坐标链路部署前验收

本机软件和隔离 ROS 停车场景通过。尚未验收 NX、真实驱动与机械停车。本轮没有远程部署、操作机器人、发布公共 TF 或改变生产参数。

## 确认的缺陷与修复

首次断开地图修正，目标判断与反馈串行等待两次 TF，默认 0.3 s 等待下控制周期实测约 613 ms，未满足本次选用的 350 ms 停车观察门槛。实机 YAML 的局部地图 transform_tolerance 为 10 s，不能直接用作控制等待预算。

nav2_controller/src/controller_server.cpp 的 projectGuide（40 行附近）将单次等待限制为地图容差和控制周期的较小者。isGoalReached 的投影异常向上传递，控制循环 474 行附近立即发零速、跳过本轮速度计算，仍按 failure_tolerance 判断是否中止，-1 保留无限等待语义。反馈投影失败仍进入原控制异常处理。这是单次等待上限，调度和多个成功查询仍可能超周期。低频定位修正可能导致更多零速等待，须在 NX 上核实有效样本覆盖率。

## 已通过的软件检查

- nav2_util 的 planar_frame_utils.hpp 已拒绝 |R22| < 1e-8 和水平航向模长 < 1e-9。正交旋转的左上 2×2 子矩阵行列式等于 R22。保留阈值。test_planar_frame_utils.cpp 的 RejectsSingularPlaneAndVerticalHeading 验证近奇异投影和机器人、路径的近垂直方向。
- test_regulated_pp.cpp 的 DynamicSamplesInterpolateFailAndRecover 使用非静态 tf2 Buffer。10、12 秒样本插值到 11 秒，路径末端 y=2.15 m。缺失、9 秒过去外推、13 秒未来外推均拒绝。补入 14 秒样本后 13 秒恢复，y=2.05 m。
- verifyRollback 逐字段检查进度、弧长、几何版本、锚点及有效标志、旋转命令和方向、路径旋转、XY 锁存、模式、后退状态和时间、路径来源、全局和局部路径、滞回 ID 和公开决策字段。覆盖 TF 失败、局部无解、侧向足迹导致 collision ahead 后恢复。未直接读取滞回私有缓存。
- Release 编译通过。RPP 四个 CTest 目标通过 4/4，ControllerServer 的 gctest、test_dynamic_parameters 通过 2/2。git diff --check 通过。录像脚本通过 bash -n，延时脚本用一对合成事件验证 3 μs。未重跑全量 lint。

## 已通过的 ROS 集成

tests/rpp_action_stop.py 使用 localhost、随机命名空间、独立 TF 话题与人工测试地图。启动实际 ControllerServer、RPP、安全门、twist_mux。持续提供就绪和租约，三路均有非零后停止提供 map 到 odom 动态样本，odom 到 base_link 继续。无遥控输入。按单调时钟记录故障至各订阅回调首次收到零速的时间。

| 复测 | raw ms | nav ms | cmd_vel ms | Action ABORTED |
|---|---:|---:|---:|---:|
| 1 | 93.3 | 99.8 | 100.0 | 5.004 s |
| 2 | 100.1 | 149.9 | 150.2 | 5.004 s |

三路首次零速后至中止再观察 0.55 s 均无非零回放。350 ms 取自门控默认命令有效期，用于本机回归，不能表示车辆制动距离或硬实时保证。测试使用 10 s 地图容差、5 s 失败容忍及简化地图，覆盖到驱动输入。没有启动 Go2W 驱动或验证 SDK 请求。

## 依赖与复现

nav2_util/CMakeLists.txt 45、59–61 安装 include 并导出依赖。geometry_msgs、nav_msgs、rclcpp、tf2、tf2_geometry_msgs 已在 CMake 和 package.xml 声明。两个消费者均声明 nav2_util，compile_commands.json 均含工作区安装头路径。无须新依赖。共享头为第一阶段后新增的未跟踪文件，发布源包必须包含 src/navigation2/nav2_util/include/nav2_util/planar_frame_utils.hpp、RPP 同名转发头和全部相关改动。仅复制 git diff 或仅更新插件将遗漏文件。不要跨 CPU 复制二进制。

在完整工作区使用项目既有依赖和 Humble underlay。新设备先按项目构建流程建立匹配的 Nav2 overlay，再按依赖顺序构建以下包。本机沿用已构建的 nav2_util 并重编两个消费包。

```bash
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
source install/local_setup.bash
colcon build --packages-select nav2_util nav2_controller nav2_regulated_pure_pursuit_controller --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/local_setup.bash
ctest --test-dir build/nav2_controller -R 'gctest|test_dynamic_parameters' --output-on-failure
ctest --test-dir build/nav2_regulated_pure_pursuit_controller -R 'test_(regulated_pp|local_plan|path_hysteresis|planar_frame_utils)' --output-on-failure
python3 tests/rpp_action_stop.py
```

## 真机验收清单（未执行）

在已授权设备上设置 NS 为实际机器人名称，无前导斜线。使用上面的环境，先检查当前 domain、时钟、实际 frame 和发布者。记录脚本 Ctrl+C 正常结束。

```bash
ros2 topic list --no-daemon --spin-time 5
ros2 lifecycle get "/$NS/controller_server"
ros2 topic info -v "/$NS/cmd_vel"
timeout 6 ros2 topic echo --once "/$NS/odom" nav_msgs/msg/Odometry --qos-reliability best_effort
timeout 6 ros2 run tf2_ros tf2_echo "$NS/map" "$NS/odom"
timeout 6 ros2 run tf2_ros tf2_echo "$NS/odom" "$NS/base_link"
bash scripts/record_rpp_acceptance.sh "$NS"
```

1. 静止检查定位、有效 TF、Controller active、无遥控抢占和唯一复用输出。按实际 PID 核对 /proc/PID/exe、maps 中 controller_server、RPP、nav2_util、costmap 来源。
2. 由现场人员在受控场地和可独立急停条件下授权短程弯道、绕障、坡面及终点对齐。检查局部路径、跟踪路径和前视点同属局部地图，路径起点在机器人附近，无异常跳段。目标误差按当前 GoalChecker 容差及 stateful 判定。
3. 先在驱动隔离台架验证定位中断与取消。对照 bag 检查 raw、nav、cmd_vel 零速顺序、Action 结果、无非零重放。门控或租约丢失可提前归零。真机另测 SDK、编码器速度、制动距离及停止后恢复，按现场安全限值验收。任一环节持续非零或位置失真即停止验收。

## NX 耗时采集方案（未执行）

使用匹配 NX 内核的 perf、带调试行信息的 Release 副本和实际映射的 ELF。在独立性能测试环境用 perf probe -x 和 objdump -dSl 确认指令边界，每段设置同线程 begin/end uprobes。优化可能合并行，不能直接套用其他构建的偏移。建议阶段如下。

| 名称 | 起止 |
|---|---|
| cycle | ControllerServer 每轮开始到 loop_rate.sleep 之前，不计主动休眠 |
| goal_tf、feedback_tf | 两处 projectGuide 内 lookupTransform 前后，按调用点区分 |
| tf | RPP 502–508 两次查询区域 |
| copy | 534 行 std::apply 快照构造前后，包含滞回复制 |
| theta | 1604 行 generatePath 调用前后 |
| hysteresis | selectLocalPath 内 select 调用前后 |

示例中 ELF、SYMBOL 为实际路径和符号，BEGIN、END 为该函数内十六进制偏移。为每段更换事件名并确认 probe 列表。对异常出口单独打点，未配对样本不能直接纳入结论。

```bash
perf probe -x "$ELF" --add "rppcheck:rpp_copy_begin=$SYMBOL+$BEGIN"
perf probe -x "$ELF" --add "rppcheck:rpp_copy_end=$SYMBOL+$END"
perf record -e 'rppcheck:*' -p "$PID" -o rpp.data -- sleep 60
perf script -i rpp.data --ns -F tid,time,event | python3 scripts/rpp_latency.py
perf probe --del 'rppcheck:*'
```

分别记录空旷、绕障和定位抖动，注明 CPU 频率、温度、路径点数及触发次数。脚本按线程和阶段配对，输出最近秩 P50/P95/P99/max 毫秒和计数。检查丢事件及未配对，低频 Theta* 需延长采集。比较无探针基线，20 Hz 的预算为 50 ms，报告超期次数和最长阻塞。无 NX 实测分位数。

## 未通过项和独立工单

- 初测停速超时，修复后两次通过。测试进程清理阶段仍见 velocity_gate.py 在 SIGINT 后向已失效的 rclpy context 发布最终零速时报 RCLError。此时 Action 已中止且零速观测结束。独立跟踪门控进程退出与驱动看门狗，不能依赖 finally 的零速。
- 地图外预测中心及部分 unknown 情形仍可能返回无碰撞，单独评估地图边界与未知区策略。
- 单调进度遇自交路径或定位大跳可能跳段且无法回退，单独设计进度重匹配。
- 未覆盖遥控高优先级覆盖、真实 DDS 丢包、设备断电、真实定位频率与机械停车。首次部署前需验证共享头随源码分发及 NX 独立构建。
