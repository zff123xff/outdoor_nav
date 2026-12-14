# RPP 坐标链路第二阶段审计

## 发布与控制契约

第一阶段的 yaw 逆旋转在倾斜机身上不能表示完整的基座逆变换。RPP 的 regulated_pure_pursuit_controller.cpp 中 transformGlobalPlan（约 1265 行）仅在内部使用无 frame 的二维相对路径。前视、曲率、路径角与旋转仍使用该平面。received_global_plan 直接发布裁剪后的局部点，lookahead_point 在 613 行附近用机器人平移和 yaw 正旋转还原，两者使用 costmap global frame、位姿时刻和机器人高度。local_plan 仍为局部规划平面。RPP_TRACE 区分 carrot_planar 和 carrot_planning。速度保持本体语义。

仓库内 go2_sim.rviz、map_editor/navigation.rviz 按消息 frame 渲染，bringup/nav2.py 按话题名转发。未发现依赖旧基座数值的内部控制消费者。外部订阅者须读取 header。local_plan 的 configure、activate、deactivate、cleanup 均有对应操作，保留原实现。

## 任务平面与目标

backend_node.cpp 480–488 使用完整旋转，map_to_odom_tf.py 25–32 直接广播修正。无法保证严格 SE(2)。旧算法对机器人高度的 XY 导数为 (R02,R12)/R22，倾斜时非零。

将二维任务定义在源地图 z=0 平面，局部规划使用目标 XY 正交投影。共享 nav2_util/include/nav2_util/planar_frame_utils.hpp 的 transformPathToPlane 采用 p'=R[0:2,0:2]p+t_xy，方向向量用同一矩阵后取 atan2。输出高度只用于表达平面。该选择适用于二维栅格路径，不表示地形表面，倾斜时投影不保长度。机器人仍按完整刚体变换处理。原 RPP 头保留命名空间别名。

controller_server.cpp 的 projectGuide、computeAndPublishVelocity 和 isGoalReached 与 RPP 使用同一投影。按各自机器人采样时刻查 TF，目标检查与控制各自取位姿，并非跨回调原子快照。反馈计算局部平面最近离散点至终点弧长。RPP 664 行附近直接用局部 XY 差平方和比较，与 SimpleGoalChecker 103–117 的闭区间一致。最终角误差使用投影任务终点航向与机器人航向，保持 stateful 和原角容差。

## 滞回和失败处理

旧的远端目标差会放大旋转，逐帧更新基准又会吞掉累计漂移。getLocalPlan 1485、1549 附近保存选路时局部引导首尾的源索引和局部位置。对相同索引比较累计位移，超过当前分辨率时清除旧路线并重新评分。一个栅格宽是离散规划的空间尺度，沿直线段的仿射位移范数不超过两端最大值。该判据不保证弯道内部不跨格，也不替代每周期连接段、代价和足迹复核。短距离内超过一格的定位抖动仍可能导致重选。任务身份仍取原始目标。全局单调最近点搜索在自交路径或大修正后可能跳段且无法回退，属于原策略，未改写。

RPP 528、759 行附近在 TF 成功后保存进度、弧长、几何版本、保留路径、锚点、旋转、XY 锁存及后退状态，异常恢复并重抛。调试路径可在碰撞拒绝前发出，不能视为运动授权。状态备份增加一次保留路线复制，Jetson 耗时未测。Server 原本已先发反馈再发速度，但反馈 TF 可能在控制状态提交之后失败。现在先投影并校验反馈距离，再调用插件，失败走原 failure_tolerance 和零速分支，失败周期跳过反馈。未改变超时参数。

## 兼容性

NavFn 中间点写单位四元数，直线和网络规划器构造方向，任务 Python 端存在按 yaw 构造及透传路径。无法保证外部输入，保留无效四元数拒绝。Server 拒绝空任务，插件直接 setPlan 空路径仍清状态。Theta* 连续起点可能改变首段穿角，smoothLocalPath 1640 行复用原采样及对角检查，失败返回空路径。未修改搜索代价、控制参数、TF 发布或定位。

## 本机验证

加载 ROS helper 和 install/local_setup.bash 后执行

```bash
colcon build --packages-select nav2_util nav2_controller --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon build --packages-select nav2_regulated_pure_pursuit_controller --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
ctest --test-dir build/nav2_regulated_pure_pursuit_controller -R 'test_(regulated_pp|local_plan|path_hysteresis|planar_frame_utils)' --output-on-failure
ctest --test-dir build/nav2_controller -R 'gctest|test_dynamic_parameters' --output-on-failure
```

三个包构建成功。最终分别通过 4/4 和 2/2 个测试目标。新增 test_regulated_pp.cpp 的 EquivalentCurvesAndBlockedGuides 固定 0.1 m 栅格和倾斜机器人，对单位、10 m、90°、组合变换及 unit_N/map 比较弯道和障碍场景的路径 XY、实际订阅前视点、曲率、速度、候选代价和来源，数值容差 1e-6。验证多周期保留、0.04/0.08/0.12/0.65 m 修正、缺 TF 后恢复、无可用路径回滚、目标旋转与后退。初次错误要求绕障立即前进，实际四组均先对齐路径，已改为断言零线速和正角速。test_planar_frame_utils.cpp 同时改变源高度和机器人高度。goal_checker.cpp 的 TiltAndStatefulBoundary 验证倾斜变换、0.25 m 边界及最终航向锁存。

ldd -r 未见缺库或未解析符号。独立 /audit_rpp2 实例 configure 服务返回成功，/proc/exe 和 maps 确认 controller_server、server_core、RPP、costmap、nav2_util 来自本工作区。未激活实机控制。git diff --check 通过，保留第一阶段和其他已有改动。未重跑全包 lint。

合成修正通过替换缓冲区静态样本实现。未覆盖真实动态 TF 插值和外推延迟、完整 Action 超时停车、碰撞拒绝后的所有字段逐项断言、多个机器人并发、实机坡道和 Jetson 性能。未远程部署或发送运动目标。
