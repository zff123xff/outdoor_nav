# rtsp_camera_ros2

独立的 ROS 2 Humble RTSP 接收节点，通过 GStreamer C API 使用 NVIDIA `nvv4l2decoder` 解码 H.264/H.265，并发布 `sensor_msgs/msg/Image`（`rgb8`）。不依赖 YOLO、OpenCV 或 FFmpeg 子进程。运行设备必须提供 `rtspsrc`、对应 RTP depay/parser、`nvv4l2decoder`、`nvvidconv`、`videoconvert` 和 appsink 插件；缺少 NVIDIA 解码链路时节点会报告错误并重试，不切换软件解码器。

## 编译

```bash
source "${CODEX_HOME:-$HOME/.codex}/ros/setup.bash"
colcon build --packages-select rtsp_camera_ros2 --symlink-install
source install/local_setup.bash
```

GStreamer 开发文件通过 `pkg-config` 查找：`gstreamer-1.0`、`gstreamer-app-1.0`、`gstreamer-video-1.0` 和 `gstreamer-rtsp-1.0`。Jetson 上先确认插件存在：

```bash
gst-inspect-1.0 nvv4l2decoder
gst-inspect-1.0 nvvidconv
```

## 启动

```bash
ros2 launch rtsp_camera_ros2 rtsp_camera.launch.py namespace:=/robot_1
```

默认参数位于 `config/camera.yaml`。也可以直接运行并指定参数文件：

```bash
ros2 run rtsp_camera_ros2 rtsp_camera_node --ros-args \
  -r __ns:=/robot_1 --params-file src/rtsp_camera_ros2/config/camera.yaml
```

`image_topic` 是相对话题，默认解析为 `/robot_1/front_camera/image_raw`。支持 `codec: auto|h264|h265`；`auto` 根据 RTSP 动态 pad 的 caps 判断。RTSP 固定使用 TCP。解码后不缩放；appsink Caps 自动携带实际宽高。行跨度通过 `GstVideoFrame` 读取并逐行复制到紧凑 RGB8 数据。GStreamer 回调只覆盖最新帧，ROS 发布采用 Sensor Data QoS（BEST_EFFORT、VOLATILE、depth 1）。

网络错误、EOS、硬件链路错误或超过 `frame_timeout_ms` 无帧时，节点释放 pipeline，并在 `reconnect_interval_ms` 后重建。发布线程使用帧进入 appsink 回调时的 ROS 时间戳。每 5 秒输出成功发布数量和对应 FPS。

## 推流和验证

下面示例将本机测试片段推送到已运行的 MediaMTX（请按测试主机调整地址）：

```bash
ffmpeg -re -stream_loop -1 -i test.mp4 -an -c:v libx264 -vf scale=1280:720 \
  -r 30 -tune zerolatency -f rtsp -rtsp_transport tcp rtsp://192.168.55.100:8554/camera
```

4K 测试可将滤镜改为 `scale=3840:2160`，并使用具备足够编码能力的推流主机。节点验证命令：

```bash
ros2 topic list
ros2 topic info /robot_1/front_camera/image_raw -v
ros2 topic hz /robot_1/front_camera/image_raw --qos-reliability best_effort
ros2 topic echo /robot_1/front_camera/image_raw --field width --once --qos-reliability best_effort
```

对于 RGB8，`step` 应为 `width * 3`，数据长度应为 `height * step`；3840×2160 时是 24,883,200 字节。实际话题传输能力也受 DDS、订阅端和内存带宽影响，节点日志统计的是本地成功 publish 数量。

## 硬件开机启动与 Foxglove

`bash launch_real.sh` 默认包含 RTSP 节点；已有 hardware systemd 启动入口无需新增导航进程。
独立测试可执行：
```bash
ros2 launch robot_launch hardware.launch.py robot_namespace:=robot_1 \
  use_go2w_driver:=false use_mid360:=false use_mavros:=false \
  use_rtsp_camera:=true
```
正常启动可使用 `use_rtsp_camera:=false` 关闭相机，或
`use_camera_preview:=false` 仅保留原始 RGB8 图像。自定义配置使用
`camera_params_file:=/absolute/path/camera.yaml`（系统服务也可设置
`CAMERA_PARAMS_FILE` 或 `USE_RTSP_CAMERA=false`）。默认相机 YAML 用
`/**/rtsp_camera_node` 匹配命名空间；空 frame_id 按 namespace 推导。
修改原始 image_topic 时需同步修改 YAML 中 preview 的输入 image_topic。

预览单独运行在 rtsp_camera_preview 进程中（依赖 python3-pil），仅有预览
订阅者时才订阅原图。默认最多 5 Hz、960x540、JPEG quality 70，
保留原始帧时间戳，丢弃超过 0.5s 的帧，不积压或重发历史帧。
Foxglove 只允许 `/<namespace>/front_camera/preview/compressed`，
原始 image_raw 不加入 WebSocket 白名单。使用 Image 面板并选择该话题，
或导入 tools/foxglove_operator/layouts/robot_1.json 的「前视视频」标签。
原始视频仍可能消耗本地 DDS 带宽；在目标 Jetson 上测量 CPU、DDS 与导航延迟。
无视频或预览失败不阻塞导航，不自动修改相机网络配置。
