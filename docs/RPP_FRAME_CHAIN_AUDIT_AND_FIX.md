# RPP / Theta* 坐标链路审计与修复报告

## 1. 范围与结论

本次检查覆盖 ControllerServer 接收路径、RPP 的控制入口、路径匹配与裁剪、Supplied Path、Theta*、平滑与插值、Path Hysteresis、base_link 跟踪路径、前视点与目标对齐、碰撞预测、后退恢复、Action 反馈及 GoalChecker。

已确认的主要故障是：RPP 原本直接把 ControllerServer 传入的机器人 pose 与全局 Path 做最近点和局部代价地图查询；而输入 pose 的 frame 与全局 Path 的 frame 不保证相同。原实现还会直接裁剪 `global_plan_`，然后将 `global_plan_` 的 header 继续当作局部路径 header。局部规划路径随后逐点调用 TF 时忽略转换结果。除此之外，将规划路径复制到新的 `remaining_plan` 后，两个迭代器仍错误地与原 `global_plan_` 比较，属于未定义行为。

当前配置实测/源码配置中，local costmap 使用 `odom`，global costmap 与全局规划使用 `map`，机器人 base frame 为 `base_link`（参数会按 namespace 展开）。修复后，RPP 每周期先将机器人 pose 与一份全局路径副本转换到 `costmap_ros_->getGlobalFrameID()`，之后所有局部几何和地图查询统一在 costmap frame；跟踪路径在控制器内部以平面变换转换到 `costmap_ros_->getBaseFrameID()`。没有新增 TF broadcaster 或坐标系。

## 2. 修复前数据链路与真实 frame

1. `ControllerServer::setPlannerPath()` 接收任务 Path，原样调用控制器 `setPlan()`，同时保存 `current_path_` 和任务终点。Path 的坐标由 `Path.header.frame_id` 定义；PoseStamped 的非空 frame 原先未校验是否冲突。
2. `ControllerServer::getRobotPose()` 通过 `Costmap2DROS::getRobotPose()` 取得 costmap global frame 下的机器人 pose，并拒绝超过 transform tolerance 的缓存 pose。当前 local costmap 配置为 `odom`，所以 RPP 通常收到 `odom` pose，但插件接口本身没有保证它总与全局路径同 frame。
3. 旧 `getLocalPlan()` 对原始全局路径直接做最近点距离、裁剪进度、`worldToMap()`、footprint 边界和障碍代价判断。其机器人 pose 来自 ControllerServer（通常 odom），路径点通常 map；这些比较和地图查询坐标并不一致。函数还直接擦除 `global_plan_.poses`，导致任务原路径、任务终点身份和索引进度混为一体。
4. Supplied Path 检查把机器人位置作为起点、原始全局点作为后续点，未经变换插值和查询局部 costmap。Theta* 同样接收不同 frame 的起点和终点。Theta* 内的 `worldToMap()` 返回值被忽略，失败时未初始化的格子索引仍可能进入搜索。
5. 局部路径 header 被赋为全局路径 header，即使路径数值已来自 costmap world/grid。pose header 也没有统一设置。Path Hysteresis 的投影、几何和代价积分要求 candidate、robot、map 在同一个世界坐标系，旧调用没有建立此约束。
6. 旧 `transformGlobalPlan()` 再把局部路径逐点 TF 到 base frame，但忽略 `transformPose()` 的返回值，失败时仍可能把默认或未变换 pose 交给 RPP。其 3D 距离和把路径 z 改成机器人 z 的处理也会让高度差与 roll/pitch 影响水平几何。
7. RPP 的 carrot、曲率和路径航向误差本来是在 base_link 数值下计算；如果上一步的转换失败或 frame 被错误标记，这些数学计算本身虽在局部 frame 内，却跟踪错误位置。最终任务目标则从原始全局 Path 取出并独立 TF，可能与局部路径使用不同的时间及高度语义。
8. 后退恢复、`costAtPose()`、`isCollisionImminent()`、`inCollision()` 和 footprint checker 的坐标约定都是 costmap world，但旧路径没有在唯一入口明确规范化机器人 pose。碰撞弧话题标记 costmap global frame；只有其数值也在该 frame 时才正确。
9. ControllerServer 的 Action feedback 曾直接用 odom pose 和原始全局 Path 求 3D 最近点，故不同 frame 时剩余距离反馈也错误。GoalChecker 的位置比较本身使用同一 costmap global frame 的机器人 pose与经 TF 转换的任务终点，并按 XY 平方距离计算；但 ControllerServer 忽略了终点 TF 转换失败结果。

### 关键旧问题的源码位置

- RPP 旧控制入口及局部路径调用：`regulated_pure_pursuit_controller.cpp` 的 `computeVelocityCommands()`（现约第 481 行起）。
- Path 接收及 header/pose 处理：同文件 `setPlan()`（现约第 1194 行起）。
- 路径裁剪、最近点、局部目标、Supplied Path 与 Theta* 调用：`getLocalPlan()`（现约第 1372 行起）。其中原本 `remaining_plan` 使用了错误的 `global_plan_` 迭代器比较；现已改用同一容器的迭代器。
- Theta* 格子索引转换：`theta_star.cpp` 的 `setStartAndGoal()`（现约第 34 行起）。
- Hysteresis 的局部路径裁剪、代价和选择：`path_hysteresis.cpp` 的 `remaining()`、`score()`、`select()`（现约第 97、165、235 行）。
- ControllerServer 的 pose 输入：`controller_server.cpp` 的 `getRobotPose()`（约第 677 行）及调用 controller 的 `computeAndPublishVelocity()`（约第 512 行起）。
- ControllerServer 反馈最近点和 GoalChecker：`controller_server.cpp` 原约第 580 行及 `isGoalReached()`（现约第 680 行起）。
- 运行参数：`src/robot_launch/config/go2w_nav2.yaml` 中 global costmap `map`、local costmap `odom`（约第 146、168 行）。

## 3. 修复后的完整数据链

```text
ControllerServer 收到 Path（Path.header.frame_id 定义全局路径 frame）
  ├─ 校验 Path/Pose frame；RPP 保存原始任务路径，不在控制周期内裁剪它
  ├─ ControllerServer 用 costmap frame 获取并检查新鲜机器人 pose
  ├─ RPP 以 pose.header.stamp 建立本控制周期 TF 时间基准
  │    ├─ lookupTransform(costmap frame <- pose frame)
  │    └─ lookupTransform(costmap frame <- global Path frame)
  ├─ 机器人完整 3D pose 转到 costmap frame；用于 XY 导航的 heading 投影到该 frame 的水平面
  ├─ 全局路径副本按同一 TF 快照投影到 robot 所在的局部导航平面
  ├─ 2D 最近点、单调路径索引、局部目标、costmap/footprint、安全连接段
  ├─ Theta* 或 Supplied Path → 平滑/插值 → Path Hysteresis
  │    全部位于 costmap_ros_->getGlobalFrameID()
  ├─ transformGlobalPlan：对同一平面位姿做逆平面刚体变换
  │    所有有效跟踪点位于 costmap_ros_->getBaseFrameID()
  ├─ lookahead、曲率、路径航向和旋转控制均使用 base frame
  ├─ 任务终点先在 costmap 平面与机器人做 2D 相对变换，再做目标距离/航向判断
  ├─ 速度约束查询 costmap frame；碰撞预测和 backup 也使用 costmap frame
  └─ TwistStamped 标记 base frame；ControllerServer 异常时输出零速度
```

### 关键变量语义

| 变量 | 修复后 frame / 含义 |
|---|---|
| `global_plan_` | 任务原始 Path frame（通常 map）；只在新任务设置时替换，不被每周期擦除 |
| `planning_global_plan` | 当前控制周期的临时路径副本；costmap global frame，Path/Pose header 和时间戳一致 |
| `pose` 参数 | ControllerServer 输入 pose，frame 由其 header 明确给出 |
| `planning_pose` | 通过当周期 TF 变换后的机器人 pose；costmap global frame；真实变换位置保留，heading 使用水平投影 |
| `global_plan_progress_index_` / `global_base_s_` | 原始任务路径对应索引与二维累计进度；仅从已提交进度向前匹配，不因 TF 变换覆盖原始路径 |
| `goal` / Theta* 起终点 | costmap global frame 下的世界坐标；Theta* 的 `coordsW` 是 costmap world 米制坐标 |
| `local_plan_` / Hysteresis candidate 和 retained path | costmap global frame；path 与每个 pose header 一致 |
| `transformed_plan`、carrot | base frame；Z 清零，仅用于二维 RPP 跟踪 |
| `final_goal_in_base` | 任务路径末点先投影在 costmap 水平面，再相对机器人变换到 base 平面；不是局部绕障终点 |
| `cmd_vel` | TwistStamped frame 为 robot base frame，速度语义仍为本体速度 |

## 4. 修改内容及原因

### RPP 控制入口与路径

`computeVelocityCommands()` 现在从 `getGlobalFrameID()` 和 `getBaseFrameID()` 获取实际 frame。对输入 pose frame 与原始 Path frame，分别以输入 pose 的时间戳查询 costmap frame 下的 TF。查询在 costmap mutex 之前完成，避免等待 TF 时持有地图锁。同 frame 时显式采用 identity 变换；没有隐式假设 map 与 odom 重合。

新建的 `planar_frame_utils.hpp` 集中处理有限数值、四元数、刚体 TF 与平面投影。机器人 pose 的位置按完整 SE(3) 变换；heading 由变换后的本体 +X 方向投影到 costmap XY 平面。路径各点使用同一个 TF 快照，并以目标机器人所在平面作为导航平面。全局 Path 不被覆盖。

`setPlan()` 明确规定：非空 pose 的空 `header.frame_id` 继承其所属 `Path.header.frame_id`；非空但与 Path 冲突则拒绝；非有限位置或无效四元数拒绝。该继承是 ROS Path 的统一 frame 语义，不是坐标变换。空任务路径用于清状态。

`getLocalPlan()` 仅接受相同 costmap frame 的机器人 pose 和引导路径。最近点与累计进度使用 2D XY 距离；它生成路径副本并保留原始路径。局部地图查询、目标 footprint、heading、Supplied Path 插值和 diagonal corner 检查都在这个统一 frame 完成。修复了从 `remaining_plan` 构造后，错误地拿 `global_plan_` 迭代器和其 `end()` 比较的问题。

### Theta* 与 Hysteresis

Theta* 的 `setStartAndGoal()` 现在校验起终点 frame 相同、坐标有限，且两个 `worldToMap()` 均成功才允许搜索；失败会清空路径并让 `isUnsafeToPlan()` 报告无效。`mapToWorld()` 输出仍表示 costmap 世界坐标米制点。起点保留输入的连续世界坐标，避免格子中心半格偏移造成机器人刚启动时的虚假横向追踪；中间和终点仍使用实际搜索格子的中心坐标，未改变搜索代价或启发式。

Path Hysteresis 的 candidate、robot 和 Costmap2D frame 不一致时清除旧选择并返回失败理由；代价与几何函数拒绝空 frame/冲突 pose frame。任务身份仍由 `setPlan()` 的原始任务终点维护，不把每周期 map→odom 转换后的目标当成新任务。若投影到 costmap frame 的任务终点发生超过 `max(0.5 m, 3 cells)` 的 XY 修正，或航向在局部地图尺度产生相同量级侧移，则清除 retained route；较小变化仍由原有路线连接、路径代价和 footprint 安全检查重新验证。没有每周期 reset。

### base_link 跟踪、目标、碰撞和后退

`transformGlobalPlan()` 不再逐点 TF 或忽略转换结果；它验证局部路径与机器人都在 costmap frame 后，用同一机器人平面位姿做逆平面变换至 base frame。所有输出点 finite、header 正确，Z 置零。局部原路径不再被此函数裁剪破坏。

Carrot、曲率与路径航向仍在 base frame 计算；任务终点距离与目标航向从本周期投影的真正全局终点求得。`costAtPose()`、碰撞预测、footprint、backup 寻路和后退距离都使用 `planning_pose`（costmap frame）。碰撞弧 header 使用 costmap frame，前视点与 RPP path 使用 base frame。日志将原先容易误读为 map 的 `carrot_global_x/y` 改为 `carrot_planning_x/y`，且只在 trace 开启时输出 frame、时间和局部路径端点信息。

新增生命周期 publisher `local_plan`，发布进入 base frame 变换前的局部规划路径；RViz 配置增加该路径与 collision arc 显示。`received_global_plan` 仍是实际交给 RPP 的 base-frame 跟踪路径。

### ControllerServer 与 GoalChecker

ControllerServer Action feedback 现在先将机器人 pose 转到 `current_path_.header.frame_id`，再以二维 XY 距离寻找最近路径 pose；TF 失败会明确抛出控制异常，不再比较不同 frame 的坐标。路径中有非空但冲突的 Pose frame 会在接收时拒绝。

`isGoalReached()` 现在检查任务终点 TF 转换结果；失败记录原因并返回未到达，不把默认 Pose 交给 GoalChecker。SimpleGoalChecker 的 XY 判断使用 `dx² + dy²`，不使用高度差；stateful 行为和 goal checker reset 时机保留。

## 5. TF 时间和二维导航平面

一次控制周期以 `pose.header.stamp` 构造 `control_time`。机器人 pose 与静态全局路径副本都在这个时间查询 `costmap_frame <- source_frame`，使用现有 `transform_tolerance_` 作为有界等待。路径每个点使用同一份 `TransformStamped`，不逐点取不同 TF 时间。TF 查询在 costmap 锁外完成；锁内只做代价地图访问与规划。

设 source→planning 的刚体变换为 `p_t = R p_s + t`。全局二维路径点的 source X/Y 固定，其 source Z 通过以下方程求得，使该点正好落到机器人所在 planning 水平面 `z_p`：

```text
z_s = (z_p - t_z - R_20 x_s - R_21 y_s) / R_22
```

随后使用完整 SE(3) 变换得到 planning X/Y，并把导航路径 Z 设为 `z_p`。当 `|R_22|` 接近 0（变换把 source 水平面变成近垂直平面）时拒绝本周期，避免不稳定投影。该投影保留姿态 TF，不修改 TF，也不把真实 base roll/pitch 清零。机器人自身 pose 保留完整变换后的位置；导航 heading 是本体 +X 在规划水平面的投影。Base-frame 跟踪位置使用机器人 yaw 的二维逆旋转：`x_b = cos(yaw) dx + sin(yaw) dy`、`y_b = -sin(yaw) dx + cos(yaw) dy`，跟踪路径 Z=0。

## 6. 异常行为与未改变的安全策略

空 frame、Path/Pose frame 冲突、NaN/Inf、无效四元数、TF lookup 失败、接近垂直的平面变换、空局部路径、Theta* 起终点越界、局部规划无目标或跟踪路径无效都会阻止当前控制命令形成，并抛出 `PlannerException`。ControllerServer 的 controller exception 处理发布零速度；若 TF/导航数据在控制循环入口不可用，也发布零速度并保留动作等待数据恢复。GoalChecker TF 失败不报告到达。没有使用原始未变换坐标、单位变换兜底、上一周期命令或上一次路径来继续运动。

保留了现有碰撞阈值、未知区域策略、后退触发条件、恢复安全扫描、RPP 速度约束、Theta* 搜索代价、路径平滑策略、旋转方向锁定及加减速策略。`inCollision()` 现有策略仍是：机器人中心超出 costmap 时记录警告并返回“不碰撞”；处于 tracking unknown 的 footprint 返回“不碰撞”。这是原有行为，本次没有放宽或改变；它表示 costmap 太小或 unknown tracking 模式下的安全边界仍依赖配置和局部规划裁剪，需要在实机配置审查中确认。

## 7. 测试、编译与运行时检查

编译命令：

```bash
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
source install/local_setup.bash
colcon build --packages-select nav2_regulated_pure_pursuit_controller nav2_controller \
  --build-base build --install-base install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

结果：`nav2_regulated_pure_pursuit_controller` 与 `nav2_controller` 均 Release 编译成功。RPP 插件和 ControllerServer 运行时共享库均从本工作区 `install/` 构建。没有改变 ROS controller plugin 的虚接口；RPP 具体类布局变化随该插件共享库一并编译。

已执行测试：

| 验收 | 实际覆盖 | 结果 |
|---|---|---|
| 单位变换/同 frame | 同 frame 局部规划回归与帧工具测试 | 通过 |
| 平移 + 90°旋转 | ControllerServer/RPP 集成测试：map 路径相对 local costmap 有 10 m 平移及 90°旋转；路径在 costmap frame 沿 +X，命令前进且角速度为 0 | 通过 |
| 组合变换 | 工具测试校验完整 3D 旋转/平移与路径水平投影 | 通过 |
| 高度差与 roll/pitch | 不同 source Z 投影到同一目标水平面，XY 相等；机器人 pose 仍保留完整 SE(3) 位置 | 通过 |
| frame/数值异常 | 冲突 frame、NaN 路径点在工具和 setPlan 测试中拒绝 | 通过 |
| 缺失 TF | RPP 控制入口没有控制周期 TF 时抛出 `PlannerException` | 通过 |
| Theta*/Supplied/Hysteresis 回归 | 障碍绕行、safe supplied 路径、足迹裁剪、滞回路线、旋转和后退恢复现有测试 | 通过 |
| Path Hysteresis | `test_path_hysteresis`，含候选路径与保留路径 frame 不一致时清空失效保留路径的回归 | 通过 |
| ControllerServer 参数测试 | `test_dynamic_parameters` | 通过 |

实际命令：

```bash
ctest --test-dir build/nav2_regulated_pure_pursuit_controller \
  -R 'test_(regulated_pp|local_plan|path_hysteresis|planar_frame_utils)' --output-on-failure
ctest --test-dir build/nav2_controller -R test_dynamic_parameters --output-on-failure
```

结果分别为 4/4 与 1/1 gtest 通过。已另执行一次包级全测试检查；GoogleTest 通过，但包内 `cpplint` / `uncrustify` 检查报告若干既有文件格式差异（包含本次改动文件之前就存在的头文件 guard 和旧代码格式）。这不是功能测试通过的证据，也没有通过全量格式重排制造大范围无关 diff。

Release overlay 下重新构建的 RPP 插件通过 `ldd -r` 检查，Nav2 依赖解析到本工作区安装的 overlay，ROS 基础库解析到 Humble underlay；没有 unresolved symbol 或 `not found` 项。

未运行 ROS 实机或完整导航 Action 集成测试；未运行 TF 动态修正、非单位变换下障碍绕行、不同机器人 namespace 的真实 DDS/TF 多节点测试。测试 6、7、10 的运行时验收仍需要 ROS 集成/硬件环境；本次代码路径已实现相应 frame 校验，但不把编译或纯单元测试冒充真机验证。

## 8. 未修改的潜在问题与风险

- ControllerServer `isGoalReached()` 使用原始任务终点经 TF 转到 costmap frame；RPP 则将任务路径投影到机器人所在水平面。项目约束下 map/odom 的导航水平面应保持重力对齐（map→odom 的正常定位修正是平面关系），此时 XY 与 yaw 语义一致。若系统允许 map→odom 含显著 roll/pitch，GoalChecker 的完整 3D TF 目标与 RPP 的水平面投影可能产生水平位置差异；需要在 ROS 集成配置中确认 map/odom 姿态语义，不能通过更改外参或新增 TF 补偿。
- `inCollision()` 对 map 外预测点返回 false、tracking unknown 时返回 false，属于旧安全策略且本次未改变；应结合 local costmap 尺寸、unknown tracking 和 footprint 配置评估。
- 变换后的全局路径进度只向前提交，维持原有裁剪语义。map→odom 大修正会让 retained local route 失效并触发重选，但没有改变原有任务路径进度算法。
- 真机需确认 ControllerServer 接收 pose 的时间戳与 TF 缓存覆盖、map→odom 修正时路径不掉头，以及 `local_plan`、costmap、前视点和 collision arc 在 RViz 上 frame 一致。

## 9. 修改文件

- `src/navigation2/nav2_regulated_pure_pursuit_controller/include/nav2_regulated_pure_pursuit_controller/planar_frame_utils.hpp`：新增共享平面/TF 数学工具。
- `src/navigation2/nav2_regulated_pure_pursuit_controller/include/nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp`：增加显式 planning-path 参数、进度与 debug publisher 状态；移除不再使用的逐点 transform helper。
- `src/navigation2/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp`：控制入口、全局路径副本、进度、局部规划、目标与碰撞坐标统一；新增 local_plan 发布与 frame trace。
- `src/navigation2/nav2_regulated_pure_pursuit_controller/src/theta_star.cpp`、`include/nav2_regulated_pure_pursuit_controller/theta_star.hpp`：校验 frame/地图边界，保留精确连续起点。
- `src/navigation2/nav2_regulated_pure_pursuit_controller/src/path_hysteresis.cpp`：输入 frame 一致性校验与 retained route frame 约束。
- `src/navigation2/nav2_regulated_pure_pursuit_controller/test/`：变换、异常、路径和滞回测试。
- `src/navigation2/nav2_controller/src/controller_server.cpp`：feedback pose 转 Path frame、二维最近点、GoalChecker TF 失败检查及路径 Pose frame 冲突检查。
- `src/external_pkg/map_editor/navigation.rviz`：显示 costmap frame 下 `local_plan` 与 collision arc。

工作区原先已有多项未提交修改。本次没有执行 reset/checkout/clean，也保留了 RPP 文件中原有的 backup trigger threshold 修改；未把它们归为本次坐标修复内容。
