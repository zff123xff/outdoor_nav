# FAST-LIO 退化检测 / 速度融合标定报告（模板）

> **当前状态：未在目标机器人上标定。**
> 本文件是在 x86_64 Ubuntu 22.04 桌面上完成的代码与纯逻辑测试报告；
> 该机器没有 `enP8p1s0`、没有 Mid-360、没有 Can 总线/Go2，也没有可用的
> LiDAR+IMU+SportModeState rosbag。下列“待标定”项必须在 Orin NX + Go2-W
> 上执行，不能把占位值当成最终参数。

## 1. 环境与时间同步

| 项 | 值 / 状态 |
|---|---|
| 目标机 | Orin NX，`enP8p1s0` |
| PTP 能力 | 仅软件时间戳，`PTP Hardware Clock: none` |
| PTP 模式 | `ptp4l -i enP8p1s0 -S -m -l 6`（固定 `-S`，禁止 `-H`） |
| 预期同步精度 | **约 0.3–2 ms**，不宣称亚毫秒 |
| `ethtool -T` 证据 | 待 Orin 生成并写入 `docs/time_sync_env.txt` |
| Mid-360 `timestamp_type` | 待确认（PTP 类型，通常为 1） |
| SportModeState 时间基准 | `received_stamp = node->now()`；`msg->stamp` 仅诊断 |
| 本机验证 | 仅编译 + 21 个融合逻辑 gtest + 4 个点云时间 gtest；无硬件/rosbag 验证 |

## 2. 参数状态

### 2.1 已确认的功能性默认值（不是标定值）

| 参数 | 值 | 说明 |
|---|---|---|
| `mapping.lidar_update_enabled` | `true` | 任务书 Task 0.1；关闭则退化信息无输入 |
| `degeneracy.publish_en` | `true` | 发布 `/lio_degeneracy` |
| `min_effective_points` | `30` | 有效性下限，待数据确认 |
| `ground_nz_thresh` | `0.9` | 地面主导判据 |
| `lambda_n_low/high` | `0.02 / 0.05` | **仅诊断**（level 迟滞），不参与融合 |
| `degen_cond_thresh` | `0.02` | **仅诊断**（level 告警），不参与融合 |
| `k_enter/k_exit` | `5 / 5` | **仅诊断迟滞**，不参与融合 |
| `geometry_fusion.rho_low/rho_high` | `1e-5 / 1e-3` | **连续映射锚点，参与融合**；占位待标定 |
| `geometry_fusion.w_min` | `0.1` | **雷达权重下限，参与融合** |
| `hold_timeout_s` | `0.3` | 退化信息超时 |
| `sport_state.topic` | `/lf/sportmodestate` | 驱动实际话题 |
| `sport_state.max_dt` | `0.05` | 最近邻超时 |
| `sport_state.velocity_frame` | `body` | **待直线行驶确认** |
| `sport_state.frame_confirmed` | `false` | 未确认时禁止 SportState 注入 |
| `zupt.enable` | `false` | 代码默认关 |
| `sport_vel.enable` | `false` | 代码默认关 |
| `nonholo.enable` | `false` | 代码默认关 |

### 2.2 时间同步敏感参数（本项目禁止精细标定）

| 参数 | 保守值 | 取保守值的原因 |
|---|---|---|
| `sport_vel.cov_degen` | `5e-3` | v1.2 中仅作连续方向协方差的**保守下限**，不是方向权重主参数。软件 PTP 的 0.3–2 ms 抖动会放大速度残差，取得过小会把时间误差当成观测信息。 |
| `sport_vel.k_pvel` | `0.5` | P_vel 主门控若取大，会把滤波器自身的协方差过度当成外部观测的可信度；软件时间戳下取偏小值。 |
| `sport_vel.innov_gate` | `0.5 m/s` | 时间戳误差会造成 0.1–0.3 m/s 量级的假 innovation；取偏大值，避免误拒绝。 |
| `nonholo.cov` | `5e-2` | 非完整约束本身是弱约束，且依赖 body 轴与时间对齐；取偏大值，默认关闭。 |

**报告结论**：以上四项未做精细标定，原因是当前只能使用软件时间戳 PTP
（约 0.3–2 ms），精细标定会被时间同步误差淹没。若未来更换带 PHC 的网卡或
外接硬件 PTP，应重新评估这四项。

### 2.3 允许精细标定但本机未做的参数

以下参数对毫秒级时间误差不敏感，应在 Task 0 的 rosbag 上标定：

- **`geometry_fusion.rho_low`、`rho_high`、`w_min`**（连续映射锚点，参与融合）
- **`geometry_fusion.rho_baseline[3]`**（相对锚点模式；全 0 表示绝对锚点）
- `sport_vel.cov_base`
- `zupt.vel_thresh`、`zupt.yaw_thresh`、`zupt.gyro_var_thresh`、
  `zupt.hold_time`、`zupt.release_time`、`zupt.cov`
- `sport_state.max_dt`、`hold_timeout_s`
- `min_effective_points`、`ground_nz_thresh`
- `nonholo.gait_types`、`nonholo.min_speed`

**诊断参数**（不参与融合，只写报告）：`degeneracy.degen_cond_thresh`、
`k_enter/k_exit`、`level`。

## 3. baseline rosbag（待录制）

推荐在 Orin 上录制（话题按实际命名空间调整）：

```bash
ros2 bag record -o baseline_static_30s \
  /robot_1/livox/lidar /robot_1/livox/imu \
  /robot_1/Odometry /robot_1/cloud_registered \
  /robot_1/lio_degeneracy /lf/sportmodestate \
  /tf /tf_static
```

场景：

| 场景 | 时长 | 目的 |
|---|---|---|
| 静止 30 s | 30 s | ZUPT 触发率、静止漂移 |
| 空旷直线 ≥20 m | 30–60 s | 水平退化方向、速度融合效果 |
| 空旷转弯 | 30 s | 非完整约束/侧向拉扯 |
| 有墙走廊 | 30 s | 单方向退化（corridor） |
| 房间 | 30 s | 正常场景不劣化 |

同时记录 `/lio_degeneracy`（Task 1 完成后补录）和 `/lf/sportmodestate`。

## 4. 分析方法

### 4.1 退化分位数

```bash
# 回放并统计 lambda_i/N（示例：用 rosbag2 + python）
ros2 bag play baseline_open_20m
ros2 topic echo /robot_1/lio_degeneracy --field lambda_normalized
```

建议统计：

- `lambda_normalized[0]` 的 p1/p5/p25/p50/p75/p95（绝对 rho 锚点依据）；
- 每个特征方向的 `rho_k=lambda_k/N` 分位数；空旷 vs 有墙对比；
- `lambda_ratio` 分位数；
- `ground_dominant` 帧占比；
- `level` 分布（仅诊断）；
- `effective_points` 分布；
- `gating.csv` 的 `w_lidar_*`、`w_sport_*`、`c_pvel` 分位数。

历史日志（x86 上旧的 `~/.ros/log`，20 个 run，12,775 个有效点帧）的参考值：
`lambda_0/N` 中位数约 2e-5，`lambda_1/N` 中位数约 1.5e-4，
`lambda_0/lambda_2` 最大 1.65e-2；约 96% 的帧 `mean(|n_z|)>0.9`。这说明
地面主导场景下固定阈值会几乎总是进入 marginal；v1.2 不再用该 level 做融合，
而是对 `rho_k` 做连续映射。绝对锚点可能不可分，Task 5 必须按 §5.1 判定
绝对/相对/降级。

### 4.2 SportModeState 时间差

```bash
ros2 topic echo /lf/sportmodestate --field stamp
# 代码日志 [sport_state] 会打印 received/source/delta 的 min/mean/max
```

- `delta = msg->stamp - received_stamp`，仅诊断 Go2 MCU 时钟偏差；
- 融合查询的时间差是 `lidar_end_time - received_stamp`，日志字段
  `sport_age`；
- 统计超过 `sport_state.max_dt` 的比例。

### 4.3 融合日志

```bash
# 代码按 fusion.log_period_s 打印 [fusion]：
# zupt / level / ground / degen_used / have_sport / sport_age /
# sport_delta / pvel_diag / innovation /
# w_lidar / w_sport / c_pvel / injected / tag / reason
# level/ground 仅诊断；w_lidar/w_sport/c_pvel 是连续映射的实际输入。
```

`[fusion_update]` 是每次注入的 debug 日志（维度、innovation、R 对角线、
|dx_v|）；需要 `--log-level debug` 才可见。

## 5. 验收指标（与任务书 §7 对应）

| 场景 | 指标 | 通过条件 |
|---|---|---|
| 时间同步 | PTP 链路 | `timestamp_type` 为 PTP；抓包见 PTP 报文；无小时级偏差 |
| SportState 打戳 | 代码审查 | 融合只用 `received_stamp`；日志有 source/received 差值 |
| 静止 30 s | 位置漂移 | 明显小于 baseline |
| 空旷直线 | 水平漂移 | 相对 baseline 有可测量下降趋势（不设 30% 硬指标） |
| 空旷转弯 | 横向拉扯 | 无明显侧向拉扯，残差无持续超限 |
| 走廊/房间 | 轨迹差异 | 走廊 < 几 cm 或 <5%；房间不劣化 |
| 零速 | 误/漏触发 | 误触发 <1%，静止可靠触发 |
| 全关 | 行为 | 与 baseline 一致 |
| 连续几何谱 | 权重 | 空旷 `w_lidar` 明显低于有墙；非退化方向接近 1 |
| 融合代码审查 | 二值门控 | 融合权重未读取 `level`/`degen_cond_thresh` |
| 回放 | 诊断 | 能看到退化触发、补位观测、门控原因、时间差、权重分布 |
| 标定报告 | 完整性 | 已标定参数有来源；几何谱锚点判定结论；四项敏感参数保守值与原因；诊断参数声明不参与融合 |

### 5.1 几何谱锚点判定结论（Task 5 必填）

标定报告必须写明以下之一：

1. **绝对可分**：空旷与有墙的 `rho_k` 分位数不重叠，使用绝对
   `rho_low/rho_high`；
2. **相对可分**：绝对不可分，但 `rho_k / rho_k^baseline` 可分，填写
   `geometry_fusion.rho_baseline`；
3. **降级**：两者都不可分，几何谱只提供 `weak_dir` 方向，标量权重由
   `c_pvel`/innovation 统一给出，并记录降级决定。

同时报告 `w_min` 取值依据，并声明 `level`、`degen_cond_thresh`、`k_enter/k_exit`
仅诊断、不参与融合。

## 6. 已知问题与回退

1. `mapping.lidar_update_enabled=true` 可能重新暴露历史日志中的位姿跳变；
   必须把“跳变回归”作为独立检查项（`pose_trace` 的 `step_m`/`correction_m`）。
2. 坐标系未确认：`sport_state.frame_confirmed=false` 时 SportState 注入被禁用；
   直线验证后再改 `true`。
3. 四项敏感参数只给保守值；不要为了“看起来更好”而精细调参。
4. 回退：`ros2 launch fast_lio baseline.launch.py`，或把 `fusion.yaml` 中所有
   `enable_*` 设为 `false`。
5. 本机只验证了：`colcon build --packages-select fast_lio` 成功；
   `fusion_logic_test` 21/21 通过（含连续权重映射）、`mid360_point_time_test`
   4/4 通过；节点能启动并创建 `/lio_degeneracy`、`/lio_debug_info` 发布者。
   未验证：真实 PTP、Mid-360、Go2、rosbag 回放、漂移指标。
6. FAST-LIO 必须与 `go2w_driver` 使用同一套 CycloneDDS 环境（`setup_go2w.sh` /
   `deploy/nx/env.sh`），否则 `/lf/sportmodestate` 订阅存在但收不到消息。
7. `sport_state.frame_confirmed=false` 时 SportState 速度注入被禁用；
   `fusion_test.launch.py` 故意保持 false，完成直线行驶验证后再改。
