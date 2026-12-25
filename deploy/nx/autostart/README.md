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
