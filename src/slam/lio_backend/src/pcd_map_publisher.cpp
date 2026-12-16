#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

// Latched static cloud. Preserve PCD fields and coordinates exactly.
class PcdMapPublisher : public rclcpp::Node {
public:
  PcdMapPublisher() : Node("pcd_map_publisher") {
    const auto path = declare_parameter<std::string>("pcd_path", "");
    // Match the robot namespace by default; explicit launch overrides win.
    std::string ns = get_namespace();
    if (!ns.empty() && ns.front() == '/') ns.erase(0, 1);
    const auto frame = declare_parameter<std::string>("frame_id", ns.empty() ? "map" : ns + "/map");
    if (path.empty() || frame.empty() || frame.front() == '/')
      throw std::runtime_error("pcd_path and frame_id must be nonempty, frame_id must not start with '/'");
    pcl::PCLPointCloud2 cloud;
    if (pcl::io::loadPCDFile(path, cloud) < 0 || cloud.width == 0 || cloud.height == 0 || cloud.data.empty())
      throw std::runtime_error("cannot load a nonempty PCD: " + path);
    sensor_msgs::msg::PointCloud2 message;
    pcl_conversions::fromPCL(cloud, message);
    message.header.frame_id = frame;
    // Static display data, not a live sensor observation.
    message.header.stamp.sec = 0;
    message.header.stamp.nanosec = 0;
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "pcd_map", rclcpp::QoS(1).reliable().transient_local());
    publisher_->publish(message);
    RCLCPP_INFO(get_logger(), "PCD loaded: %s, %u x %u points, frame=%s, topic=%s",
        path.c_str(), cloud.width, cloud.height, frame.c_str(), publisher_->get_topic_name());
  }
private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<PcdMapPublisher>()); }
  catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("pcd_map_publisher"), "%s", e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}