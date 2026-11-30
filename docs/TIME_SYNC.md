# 时间同步：软件时间戳 PTP（Orin NX + Mid-360）

## 结论先行

- Orin NX 板载网口 `enP8p1s0` **没有 PTP 硬件时钟**，`ethtool -T` 报告
  `PTP Hardware Clock: none`。
- 因此本项目**只能**使用软件时间戳 PTP：

  ```bash
  sudo ptp4l -i enP8p1s0 -S -m -l 6
  ```

  `-S` 是软件时间戳；在该网口上使用 `-H` 是无效的，禁止改用 `-H`。
- 预期同步精度约 **0.3–2 ms**，达不到亚毫秒级。README、日志和标定报告都必须
  标注这个上限，不得宣称亚毫秒同步。
- `SportModeState` 的 `stamp` 来自 Go2 MCU，**不可作为融合时间基准**。融合一律
  使用消息到达时的 `received_stamp = node->now()`。

## 1. 为什么必须是 `-S`

`ptp4l` 的 `-H` 要求网卡提供 PHC 并支持硬件收发时间戳。`enP8p1s0` 没有 PHC，
`-H` 不能工作。`-S` 使用内核 `SO_TIMESTAMPING` 的软件时间戳，精度受中断、
调度和网络栈抖动限制，典型在 0.3–2 ms 量级。

这不是临时方案，而是当前硬件条件下的最终方案。不要引入外接硬件 PTP 网卡作为
本项目的隐含依赖；如果未来更换硬件，再重新评估精度并重新标定那四项时间同步
敏感参数。

## 2. Master：Orin NX

### 2.1 安装

```bash
sudo apt-get update
sudo apt-get install -y linuxptp ethtool tcpdump
```

### 2.2 手动启动

```bash
sudo bash scripts/ptp4l_master.sh
# 等价于：
sudo ptp4l -i enP8p1s0 -S -m -l 6
```

### 2.3 systemd

```bash
sudo cp deploy/nx/ptp4l-master.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now ptp4l-master.service
sudo journalctl -u ptp4l-master.service -f
```

`deploy/nx/ptp4l-master.service` 已固定 `ExecStart=/usr/sbin/ptp4l -i enP8p1s0 -S -m -l 6`。

## 3. Slave：Mid-360

按 Livox 官方工具/SDK 将 Mid-360 配置为 **PTP slave（UDP/IPv4）**。不同固件
版本的配置入口不同，以当前 Livox 文档为准。配置完成后检查：

1. Mid-360 的 `timestamp_type` 变为 PTP 类型（通常为 `1`，以 Livox 文档为准）；
2. 在 Orin 上能看到 PTP 报文：

   ```bash
   sudo tcpdump -i enP8p1s0 -nn 'ether proto 0x88f7'
   ```

   预期可见 `sync` / `follow_up` / `delay_req` / `delay_resp`。

3. 点云 `header.stamp` 与 Orin 的 `ros2 topic echo` / `date +%s` 在同一量级，
   没有小时级偏差。

如果 Mid-360 没有锁定 PTP，先不要跑融合验收；退化信息的时间戳会与
`received_stamp` 不同源，Task 5 的标定没有意义。

## 4. 与代码的关系

- `/lio_degeneracy` 的 `header.stamp` 使用 `lidar_end_time`，与 Mid-360 时间戳
  同源（Orin 系统时钟经软件 PTP 同步）。
- `SportModeState` 回调中用 `node->now()` 生成 `received_stamp`，**禁止**使用
  `msg->stamp`（`unitree_go/msg/TimeSpec`）作为融合基准。
- 日志中保留 `msg->stamp` 与 `received_stamp` 的差值，仅用于诊断 Go2 MCU 时钟
  偏差，不参与融合。
- 四项时间同步敏感参数（`sport_vel_cov_degen`、`k_pvel`、`innov_gate`、
  `nonholo_cov`）只给保守值，不做精细标定；详见
  `docs/FUSION_CALIBRATION.md`。

## 5. 验收命令

```bash
# 1. 网口能力（必须看到 PTP Hardware Clock: none）
ethtool -T enP8p1s0

# 2. PTP 报文
sudo tcpdump -i enP8p1s0 -nn 'ether proto 0x88f7' -c 20

# 3. ptp4l 日志
sudo journalctl -u ptp4l-master.service -n 100 --no-pager

# 4. ROS 时间戳同量级检查（替换为实际话题）
ros2 topic echo /robot_1/lio_degeneracy --field header.stamp -n 1
date +%s
```

## 6. 已知限制

- 软件时间戳的抖动会直接进入 SportModeState 速度观测的时间对齐误差；
  0.3–2 ms 对应 1 m/s 运动约 0.3–2 mm 的位置误差，速度残差会更大。
- 因此 `innov_gate` 取偏大保守值（0.5 m/s），`k_pvel` 取偏小保守值（0.5），
  `sport_vel_cov_degen` 取偏大保守值（5e-3），`nonholo_cov` 取偏大保守值
  （5e-2）。这些值不是精细标定结果，未来同步精度提升后应重新评估。
