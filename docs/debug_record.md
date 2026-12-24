# 历史 SLAM CSV 记录格式

独立的调试启动、录包、阶段标记和离线分析脚本已退役。正常导航的 LIO 诊断消息和安全检查保持原样。此页仅保留已有 CSV 记录器的数据格式，供历史数据解析使用。

## CSV 字段契约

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
- 切分：单文件超过 `csv_max_mb`（默认 200 MB）后写 `degeneracy.0001.csv` 等。


## LIO 诊断消息

早期字段契约为 `LioDebugInfo`；当前 FAST-LIO 已不提供该旧消息类型。保留历史 CSV 字段说明不代表该消息仍可用。
