# 远端硬件与上位机服务开机自启

此配置针对 `nhy@192.168.81.193:/home/nhy/ww/outdoor_nav_1111`。
`outdoor-real.service` 以 nhy 身份执行 `launch_real.sh`，启动 Go2-W、
MID360、robot_manager、限频遥测和 Foxglove Bridge。导航模式由 Foxglove
Operator Studio 通过机器人端 manager 服务按需启动/停止。

机器人内部 Cyclone DDS 仅使用 `GO2W_NET_IFACE`。无线网卡仍取得 IPv4，
用于 SSH 和 Foxglove WebSocket，但不加入 ROS 2 DDS participant 网络。
Foxglove Bridge 默认监听 8765，仅开放 manager 服务白名单和遥测话题；
请将该端口限制在可信操作网段，或使用 SSH 隧道。

安装（远端）：

```bash
sudo bash ~/ww/outdoor_nav_1111/deploy/nx/autostart/install.sh
```

安装只启用下次开机启动，不重启当前运行的硬件。请勿同时从终端再次启动硬件。
服务等待有线和无线网卡取得 IPv4；启动失败或主进程异常退出时每 10 秒重试。
停止服务会向该服务进程组发送 SIGINT，30 秒后清理未退出进程。

```bash
systemctl status outdoor-real.service
journalctl -u outdoor-real.service -b -f
sudo systemctl stop outdoor-real.service
sudo systemctl disable outdoor-real.service
```

修改域、命名空间或网卡时编辑 `robot.env`；迁移用户或项目目录时同时修改
service 和 install.sh。首次部署需重启验证实际开机时序、驱动、manager、
Foxglove 端口和点云遥测。
