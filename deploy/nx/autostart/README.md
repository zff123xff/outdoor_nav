# 远端硬件开机自启

此配置针对 `nhy@192.168.81.193:/home/nhy/ww/outdoor_nav_1111`。
`outdoor-real.service` 以 nhy 身份执行 `launch_real.sh`，启动 Go2-W、MID360、MAVROS、GPS 辅助 FAST-LIO、速度桥接和可选相机。辅助 FAST-LIO 默认常驻，不随导航模式切换；飞控速度输入默认 monitor-only。
导航仍由 map_editor 启动。驱动启动时现有逻辑会发送 BalanceStand。

安装（远端）：

```bash
sudo bash ~/ww/outdoor_nav_1111/deploy/nx/autostart/install.sh
```

安装只启用下次开机启动，不重启当前运行的硬件。请勿同时从终端再次启动硬件。
服务等待所配置网卡取得 IPv4；启动失败或主进程异常退出时等待 5 秒重试。
120 秒内最多允许启动 3 次（含首次启动），超过限制后 systemd 不再自动重试。
辅助 FAST-LIO 出现 `[LIO_SCHED_FAULT]` 时锁存故障、停止输出并以非零状态退出；
硬件 launch 将辅助 FAST-LIO 的非零退出转换为 launch 失败，systemd 重启整套硬件。
正常停止服务不会触发重启；其他子节点单独退出不一定触发整套重启。
若达到启动限制，先排查日志和故障原因，在机器人安全静止后执行
`sudo systemctl reset-failed outdoor-real.service` 和 `sudo systemctl start outdoor-real.service`。
更新本 unit 后须再次运行 install.sh 以安装配置。
停止服务会向该服务进程组发送 SIGINT，30 秒后清理未退出进程。

```bash
systemctl status outdoor-real.service
journalctl -u outdoor-real.service -b -f
sudo systemctl stop outdoor-real.service
sudo systemctl disable outdoor-real.service
```

需要修改域、命名空间或网卡时编辑 `robot.env`；迁移用户或项目目录时同时修改 service 和 install.sh。
首次安装尚需重启设备验证真正的开机时序，以及实际 LiDAR 消息接收。

## GPS + PCD 路网导航（独立服务，默认不自启）

`outdoor-gps-road.service` 只启动 GPS 路网导航，不启动 Foxglove、Operator
或导航 FAST-LIO。它依赖现有 `outdoor-real.service`，硬件服务停止时会停止导航。
安装不会启动或 enable 任何服务，也不会覆盖已有的 GPS 路网配置。

```bash
cd ~/ww/outdoor_nav_1111
sudo bash deploy/nx/autostart/install-gps-road.sh
nano deploy/nx/autostart/gps-road.env
```

填写 `GPS_ROAD_MAP_DIRECTORY`（必须存在有效 PCD 和包含至少两个参考节点的 net.yaml）。
可用 `GPS_ROAD_MAP_PATH` 明确选择该目录内的点云文件；留空默认选择 optimized_map.pcd，
其次 map.pcd。默认使用硬件辅助 FAST-LIO 点云；若要飞控 odom 去畸变，将
`GPS_ROAD_USE_GPS_LIO_CLOUD` 改为 false。可选参数文件 `GPS_ROAD_PARAMS_FILE`。
环境文件仅用于启动该服务，不会修改 GPS JSON 或地图。

先结束当前导航任务，再停止 Operator 以释放同一命名空间所有权锁。
手动启动/停止（不会开机自启；不需要 Foxglove）：

```bash
sudo systemctl stop outdoor-operator.service
sudo systemctl start outdoor-gps-road.service
systemctl status outdoor-gps-road.service
journalctl -u outdoor-gps-road.service -f
sudo systemctl stop outdoor-gps-road.service
```

直接运行的其他导航进程也必须先正常停止；GPS 路网服务会拒绝重复导航，
不会自动杀掉其他进程。手动 start 会通过 systemd 依赖启动未运行的硬件服务；
有界等待硬件节点/话题发现成功才启动导航。服务停止只关闭导航进程组，不关闭硬件。
任务仍通过 /robot_1/task 发送，无需另外的消息接口。
