#pragma once

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace rtsp_camera_ros2
{
class RtspCameraNode final : public rclcpp::Node
{
public:
  RtspCameraNode();
  ~RtspCameraNode() override;

private:
  struct Frame
  {
    std::vector<uint8_t> data;
    uint32_t width{0};
    uint32_t height{0};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    uint64_t sequence{0};
  };

  static GstFlowReturn on_new_sample(GstAppSink * sink, gpointer user_data);
  static void on_pad_added(GstElement * source, GstPad * pad, gpointer user_data);
  bool handle_sample(GstAppSink * sink);
  void handle_pad(GstElement * source, GstPad * pad);
  void reconnect_loop();
  void publish_latest();
  void stop_pipeline();

  std::string rtsp_url_, codec_, frame_id_, image_topic_;
  int latency_ms_, frame_timeout_ms_, reconnect_interval_ms_;
  bool enable_fps_log_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr publish_timer_, stats_timer_;
  std::thread worker_;
  std::atomic<bool> stopping_{false};
  std::atomic<bool> pipeline_failed_{false};
  GstElement * pipeline_{nullptr};
  GstElement * depay_{nullptr};
  std::mutex pipeline_mutex_;
  std::mutex frame_mutex_;
  Frame latest_frame_;
  uint64_t published_sequence_{0};
  uint64_t published_count_{0};
  std::chrono::steady_clock::time_point last_frame_time_;
};
}  // namespace rtsp_camera_ros2
