#include "rtsp_camera_ros2/rtsp_camera_node.hpp"

#include <gst/rtsp/gstrtsptransport.h>

#include <algorithm>
#include <cstring>
#include <sstream>

namespace rtsp_camera_ros2
{
namespace
{
GstElement * make_element(const char * factory, const char * name)
{
  return gst_element_factory_make(factory, name);
}
}

RtspCameraNode::RtspCameraNode()
: Node("rtsp_camera_node")
{
  rtsp_url_ = declare_parameter<std::string>("rtsp_url", "rtsp://192.168.144.108:554/stream=1");
  codec_ = declare_parameter<std::string>("codec", "auto");
  frame_id_ = declare_parameter<std::string>("frame_id", "");
  if (frame_id_.empty()) {
    const std::string ns = get_namespace();
    frame_id_ = ns == "/" ? "front_camera_optical_frame" :
      ns.substr(1) + "/front_camera_optical_frame";
  }
  image_topic_ = declare_parameter<std::string>("image_topic", "front_camera/image_raw");
  latency_ms_ = declare_parameter<int>("latency_ms", 100);
  frame_timeout_ms_ = declare_parameter<int>("frame_timeout_ms", 3000);
  reconnect_interval_ms_ = declare_parameter<int>("reconnect_interval_ms", 2000);
  enable_fps_log_ = declare_parameter<bool>("enable_fps_log", true);
  if (codec_ != "auto" && codec_ != "h264" && codec_ != "h265") {
    throw std::invalid_argument("codec must be auto, h264, or h265");
  }

  gst_init(nullptr, nullptr);
  auto qos = rclcpp::SensorDataQoS().keep_last(1);
  publisher_ = create_publisher<sensor_msgs::msg::Image>(image_topic_, qos);
  publish_timer_ = create_wall_timer(std::chrono::milliseconds(2), [this]() {publish_latest();});
  stats_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
      if (!enable_fps_log_) return;
      uint64_t count;
      uint32_t width, height;
      {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        count = published_count_;
        width = latest_frame_.width;
        height = latest_frame_.height;
      }
      RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] FPS: %.1f | Published frames: %lu | Resolution: %ux%u",
        static_cast<double>(count) / 5.0, static_cast<unsigned long>(count), width, height);
      std::lock_guard<std::mutex> lock(frame_mutex_);
      published_count_ = 0;
    });

  RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] Starting RTSP camera node");
  RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] URL: %s", rtsp_url_.c_str());
  RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] Decoder: NVIDIA nvv4l2decoder");
  RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] Codec: %s", codec_.c_str());
  RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] Image topic: %s", publisher_->get_topic_name());
  worker_ = std::thread(&RtspCameraNode::reconnect_loop, this);
}

RtspCameraNode::~RtspCameraNode()
{
  stopping_.store(true);
  if (worker_.joinable()) worker_.join();
  stop_pipeline();
}

GstFlowReturn RtspCameraNode::on_new_sample(GstAppSink * sink, gpointer user_data)
{
  return static_cast<RtspCameraNode *>(user_data)->handle_sample(sink) ? GST_FLOW_OK : GST_FLOW_ERROR;
}

bool RtspCameraNode::handle_sample(GstAppSink * sink)
{
  GstSample * sample = gst_app_sink_pull_sample(sink);
  if (!sample) return false;
  GstCaps * caps = gst_sample_get_caps(sample);
  GstBuffer * buffer = gst_sample_get_buffer(sample);
  GstVideoInfo info;
  bool ok = caps && buffer && gst_video_info_from_caps(&info, caps);
  if (ok) {
    GstVideoFrame mapped;
    if (gst_video_frame_map(&mapped, &info, buffer, GST_MAP_READ)) {
      const uint32_t width = GST_VIDEO_INFO_WIDTH(&info);
      const uint32_t height = GST_VIDEO_INFO_HEIGHT(&info);
      const int stride = GST_VIDEO_FRAME_PLANE_STRIDE(&mapped, 0);
      const auto * source = static_cast<const uint8_t *>(GST_VIDEO_FRAME_PLANE_DATA(&mapped, 0));
      if (width > 0 && height > 0 && stride >= static_cast<int>(width * 3U)) {
        Frame frame;
        frame.width = width;
        frame.height = height;
        frame.stamp = now();
        frame.data.resize(static_cast<size_t>(height) * width * 3U);
        for (uint32_t row = 0; row < height; ++row) {
          std::memcpy(frame.data.data() + static_cast<size_t>(row) * width * 3U,
            source + static_cast<size_t>(row) * stride, static_cast<size_t>(width) * 3U);
        }
        {
          std::lock_guard<std::mutex> lock(frame_mutex_);
          frame.sequence = latest_frame_.sequence + 1;
          if (latest_frame_.width != width || latest_frame_.height != height) {
            RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] Resolution: %ux%u", width, height);
          }
          latest_frame_ = std::move(frame);
          last_frame_time_ = std::chrono::steady_clock::now();
        }
      } else {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid RGB buffer dimensions or stride");
        ok = false;
      }
      gst_video_frame_unmap(&mapped);
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Could not map decoded video frame");
      ok = false;
    }
  }
  gst_sample_unref(sample);
  return ok;
}

void RtspCameraNode::on_pad_added(GstElement * source, GstPad * pad, gpointer user_data)
{
  static_cast<RtspCameraNode *>(user_data)->handle_pad(source, pad);
}

void RtspCameraNode::handle_pad(GstElement *, GstPad * pad)
{
  GstCaps * caps = gst_pad_get_current_caps(pad);
  if (!caps) caps = gst_pad_query_caps(pad, nullptr);
  const GstStructure * structure = caps ? gst_caps_get_structure(caps, 0) : nullptr;
  const char * media = structure ? gst_structure_get_string(structure, "media") : nullptr;
  const char * encoding = structure ? gst_structure_get_string(structure, "encoding-name") : nullptr;
  if (!media || std::strcmp(media, "video") != 0 || !encoding) {
    if (caps) gst_caps_unref(caps);
    return;
  }
  const bool h264 = g_ascii_strcasecmp(encoding, "H264") == 0;
  const bool h265 = g_ascii_strcasecmp(encoding, "H265") == 0 || g_ascii_strcasecmp(encoding, "HEVC") == 0;
  if ((!h264 && !h265) || (codec_ == "h264" && !h264) || (codec_ == "h265" && !h265)) {
    RCLCPP_ERROR(get_logger(), "[RTSP_CAMERA] Unsupported or mismatched stream codec: %s", encoding);
    pipeline_failed_.store(true);
    if (caps) gst_caps_unref(caps);
    return;
  }
  const char * depay_factory = h264 ? "rtph264depay" : "rtph265depay";
  const char * parser_factory = h264 ? "h264parse" : "h265parse";
  RCLCPP_INFO(get_logger(), "[RTSP_CAMERA] Codec: %s", h264 ? "H264" : "H265");

  std::lock_guard<std::mutex> lock(pipeline_mutex_);
  if (!pipeline_ || depay_) {
    if (caps) gst_caps_unref(caps);
    return;
  }
  auto * depay = make_element(depay_factory, "rtp_depay");
  auto * parser = make_element(parser_factory, "video_parser");
  auto * decoder = make_element("nvv4l2decoder", "nvidia_decoder");
  auto * converter = make_element("nvvidconv", "nvidia_converter");
  auto * rgba_filter = make_element("capsfilter", "rgba_filter");
  auto * video_convert = make_element("videoconvert", "rgb_converter");
  auto * rgb_filter = make_element("capsfilter", "rgb_filter");
  auto * sink = make_element("appsink", "image_sink");
  GstElement * elements[] = {depay, parser, decoder, converter, rgba_filter, video_convert, rgb_filter, sink};
  for (auto * element : elements) {
    if (!element) {
      RCLCPP_ERROR(get_logger(), "[RTSP_CAMERA] Required GStreamer plugin missing (hardware path requires nvv4l2decoder and nvvidconv)");
      for (auto * allocated : elements) if (allocated && GST_OBJECT_PARENT(allocated) == nullptr) gst_object_unref(allocated);
      pipeline_failed_.store(true);
      if (caps) gst_caps_unref(caps);
      return;
    }
  }
  GstCaps * rgba = gst_caps_from_string("video/x-raw,format=RGBA");
  GstCaps * rgb = gst_caps_from_string("video/x-raw,format=RGB");
  g_object_set(rgba_filter, "caps", rgba, nullptr);
  g_object_set(rgb_filter, "caps", rgb, nullptr);
  gst_caps_unref(rgba);
  gst_caps_unref(rgb);
  g_object_set(sink, "max-buffers", 1, "drop", TRUE, "sync", FALSE, nullptr);
  GstAppSinkCallbacks callbacks{};
  callbacks.new_sample = &RtspCameraNode::on_new_sample;
  gst_app_sink_set_callbacks(GST_APP_SINK(sink), &callbacks, this, nullptr);
  for (auto * element : elements) gst_bin_add(GST_BIN(pipeline_), element);
  if (!gst_element_link_many(depay, parser, decoder, converter, rgba_filter, video_convert, rgb_filter, sink, nullptr)) {
    RCLCPP_ERROR(get_logger(), "[RTSP_CAMERA] Could not link NVIDIA decode pipeline");
    pipeline_failed_.store(true);
    if (caps) gst_caps_unref(caps);
    return;
  }
  GstPad * sink_pad = gst_element_get_static_pad(depay, "sink");
  const auto link_result = gst_pad_link(pad, sink_pad);
  gst_object_unref(sink_pad);
  if (link_result != GST_PAD_LINK_OK) {
    RCLCPP_ERROR(get_logger(), "[RTSP_CAMERA] Could not link RTSP video pad (code %d)", link_result);
    pipeline_failed_.store(true);
    if (caps) gst_caps_unref(caps);
    return;
  }
  depay_ = depay;
  for (auto * element : elements) gst_element_sync_state_with_parent(element);
  if (caps) gst_caps_unref(caps);
}

void RtspCameraNode::reconnect_loop()
{
  while (!stopping_.load()) {
    pipeline_failed_.store(false);
    {
      std::lock_guard<std::mutex> lock(pipeline_mutex_);
      pipeline_ = gst_pipeline_new("rtsp_camera_pipeline");
      depay_ = nullptr;
    }
    auto * source = make_element("rtspsrc", "rtsp_source");
    if (!pipeline_ || !source) {
      RCLCPP_ERROR(get_logger(), "[RTSP_CAMERA] Missing GStreamer rtspsrc plugin");
      if (source) gst_object_unref(source);
      stop_pipeline();
    } else {
      g_object_set(source, "location", rtsp_url_.c_str(), "latency", latency_ms_, "protocols", GST_RTSP_LOWER_TRANS_TCP, nullptr);
      g_signal_connect(source, "pad-added", G_CALLBACK(&RtspCameraNode::on_pad_added), this);
      gst_bin_add(GST_BIN(pipeline_), source);
      last_frame_time_ = std::chrono::steady_clock::now();
      if (gst_element_set_state(pipeline_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
        RCLCPP_WARN(get_logger(), "[RTSP_CAMERA] Could not start pipeline; reconnecting");
        stop_pipeline();
      } else {
        GstBus * bus = gst_element_get_bus(pipeline_);
        bool reconnect = false;
        while (!stopping_.load() && !reconnect) {
          GstMessage * message = gst_bus_timed_pop_filtered(bus, 100 * GST_MSECOND,
            static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
          if (message) {
            if (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR) {
              GError * error = nullptr;
              gchar * debug = nullptr;
              gst_message_parse_error(message, &error, &debug);
              RCLCPP_WARN(get_logger(), "[RTSP_CAMERA] GStreamer error: %s; reconnecting", error ? error->message : "unknown");
              if (error) g_error_free(error);
              g_free(debug);
            } else {
              RCLCPP_WARN(get_logger(), "[RTSP_CAMERA] GStreamer EOS; reconnecting");
            }
            gst_message_unref(message);
            reconnect = true;
          }
          if (pipeline_failed_.load()) reconnect = true;
          if (!reconnect) {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            if (std::chrono::steady_clock::now() - last_frame_time_ > std::chrono::milliseconds(frame_timeout_ms_)) {
              RCLCPP_WARN(get_logger(), "[RTSP_CAMERA] No video frame for %d ms; reconnecting", frame_timeout_ms_);
              reconnect = true;
            }
          }
        }
        gst_object_unref(bus);
        stop_pipeline();
      }
    }
    if (!stopping_.load()) {
      const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(reconnect_interval_ms_);
      while (!stopping_.load() && std::chrono::steady_clock::now() < until) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
}

void RtspCameraNode::stop_pipeline()
{
  std::lock_guard<std::mutex> lock(pipeline_mutex_);
  if (pipeline_) {
    gst_element_set_state(pipeline_, GST_STATE_NULL);
    gst_object_unref(pipeline_);
    pipeline_ = nullptr;
  }
  depay_ = nullptr;
}

void RtspCameraNode::publish_latest()
{
  Frame frame;
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (latest_frame_.sequence == 0 || latest_frame_.sequence == published_sequence_) return;
    frame = latest_frame_;
    published_sequence_ = frame.sequence;
  }
  const uint32_t step = frame.width * 3U;
  if (frame.data.size() != static_cast<size_t>(frame.height) * step) {
    RCLCPP_ERROR(get_logger(), "[RTSP_CAMERA] Invalid frame data size; dropping frame");
    return;
  }
  sensor_msgs::msg::Image message;
  message.header.stamp = frame.stamp;
  message.header.frame_id = frame_id_;
  message.height = frame.height;
  message.width = frame.width;
  message.encoding = "rgb8";
  message.is_bigendian = 0;
  message.step = step;
  message.data = std::move(frame.data);
  publisher_->publish(std::move(message));
  std::lock_guard<std::mutex> lock(frame_mutex_);
  ++published_count_;
}
}  // namespace rtsp_camera_ros2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rtsp_camera_ros2::RtspCameraNode>());
  } catch (const std::exception & error) {
    std::fprintf(stderr, "[RTSP_CAMERA] Fatal: %s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
