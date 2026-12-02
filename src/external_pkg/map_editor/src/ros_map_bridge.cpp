#include "ros_map_bridge.hpp"

#include <QMetaObject>
#include <algorithm>
#include <cmath>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

class RosMapBridge::BridgeNode : public rclcpp::Node
{
public:
    explicit BridgeNode(RosMapBridge *owner)
        : rclcpp::Node("map_editor_ros_bridge"), owner_(owner)
    {
        const auto mapTopic = declare_parameter<std::string>("map_topic", "slam/occupancy_grid");
        const auto staticMapTopic = declare_parameter<std::string>("static_map_topic", "map");
        const auto poseTopic = declare_parameter<std::string>("pose_topic", "slam/map_pose");
        declare_parameter<bool>("simulation_mode", false);
        declare_parameter<std::string>("navigation_params_file", "");
        auto mapCallback = [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
                if (msg->info.width == 0 || msg->info.height == 0 || msg->info.resolution <= 0.0 ||
                    msg->data.size() != static_cast<size_t>(msg->info.width) * msg->info.height)
                    return;
                QImage image(static_cast<int>(msg->info.width), static_cast<int>(msg->info.height), QImage::Format_Grayscale8);
                for (uint32_t y = 0; y < msg->info.height; ++y) {
                    auto *line = image.scanLine(static_cast<int>(msg->info.height - 1 - y));
                    for (uint32_t x = 0; x < msg->info.width; ++x) {
                        const int8_t occupancy = msg->data[static_cast<size_t>(y) * msg->info.width + x];
                        line[x] = occupancy < 0 ? 150 : static_cast<uchar>(255 - std::clamp<int>(occupancy, 0, 100) * 255 / 100);
                    }
                }
                const double resolution = msg->info.resolution;
                const double ox = msg->info.origin.position.x;
                const double oy = msg->info.origin.position.y;
                const QString frame = QString::fromStdString(msg->header.frame_id);
                QMetaObject::invokeMethod(owner_, [owner = owner_, image = std::move(image), resolution, ox, oy, frame]() {
                    owner->forwardMap(image, resolution, ox, oy, frame);
                }, Qt::QueuedConnection);
            };
        mapSub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            mapTopic, rclcpp::QoS(1).reliable().transient_local(), mapCallback);
        if (staticMapTopic != mapTopic)
            staticMapSub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
                staticMapTopic, rclcpp::QoS(1).reliable().transient_local(), mapCallback);
        poseSub_ = create_subscription<nav_msgs::msg::Odometry>(
            poseTopic, rclcpp::SensorDataQoS(),
            [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
                const auto &q = msg->pose.pose.orientation;
                const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                const double x = msg->pose.pose.position.x;
                const double y = msg->pose.pose.position.y;
                const QString frame = QString::fromStdString(msg->header.frame_id);
                QMetaObject::invokeMethod(owner_, [owner = owner_, x, y, yaw, frame]() {
                    owner->forwardPose(x, y, yaw, frame);
                }, Qt::QueuedConnection);
            });
        initialPosePub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose", rclcpp::QoS(10));
        logSub_ = create_subscription<rcl_interfaces::msg::Log>(
            "/rosout", rclcpp::QoS(100).reliable(),
            [this](rcl_interfaces::msg::Log::ConstSharedPtr msg) {
                if (msg->msg.rfind("[pose_diag]", 0) == 0 ||
                    msg->msg.rfind("[imu_input_gap]", 0) == 0 ||
                    (msg->level < 30 && msg->name.find("co_search_engine") != std::string::npos))
                    return;  // Per-task archive records high-rate diagnostics.
                const QString node = QString::fromStdString(msg->name);
                const QString message = QString::fromStdString(msg->msg);
                const int level = msg->level;
                QMetaObject::invokeMethod(owner_, [owner = owner_, node, level, message]() {
                    owner->forwardLog(node, level, message);
                }, Qt::QueuedConnection);
            });
        const auto namespaceName = std::string(get_namespace()).substr(1);
        mapFrame_ = namespaceName.empty() ? "map" : namespaceName + "/map";
        baseFrame_ = namespaceName.empty() ? "base_link" : namespaceName + "/base_link";
        tfBuffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tfListener_ = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);
        poseTimer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
            try {
                const auto transform = tfBuffer_->lookupTransform(mapFrame_, baseFrame_, tf2::TimePointZero);
                const auto &q = transform.transform.rotation;
                const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                              1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                const double x = transform.transform.translation.x;
                const double y = transform.transform.translation.y;
                const QString frame = QString::fromStdString(mapFrame_);
                QMetaObject::invokeMethod(owner_, [owner = owner_, x, y, yaw, frame]() {
                    owner->forwardPose(x, y, yaw, frame);
                }, Qt::QueuedConnection);
            } catch (const tf2::TransformException &) {
                // The selected navigation stack may not be running yet.
            }
        });
    }

    bool publishInitialPose(double x, double y, double z, double yawRadians)
    {
        if (!initialPosePub_ || initialPosePub_->get_subscription_count() == 0)
            return false;
        geometry_msgs::msg::PoseWithCovarianceStamped message;
        message.header.stamp = now();
        const auto namespaceName = std::string(get_namespace()).substr(1);
        message.header.frame_id = namespaceName.empty() ? "map" : namespaceName + "/map";
        message.pose.pose.position.x = x;
        message.pose.pose.position.y = y;
        message.pose.pose.position.z = z;
        message.pose.pose.orientation.z = std::sin(yawRadians / 2.0);
        message.pose.pose.orientation.w = std::cos(yawRadians / 2.0);
        message.pose.covariance[0] = 0.25 * 0.25;
        message.pose.covariance[7] = 0.25 * 0.25;
        message.pose.covariance[14] = 0.25 * 0.25;
        message.pose.covariance[21] = 0.1 * 0.1;
        message.pose.covariance[28] = 0.1 * 0.1;
        message.pose.covariance[35] = 0.26 * 0.26;
        initialPosePub_->publish(message);
        return true;
    }

private:
    RosMapBridge *owner_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr mapSub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr staticMapSub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr poseSub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialPosePub_;
    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr logSub_;
    std::string mapFrame_, baseFrame_;
    std::shared_ptr<tf2_ros::Buffer> tfBuffer_;
    std::shared_ptr<tf2_ros::TransformListener> tfListener_;
    rclcpp::TimerBase::SharedPtr poseTimer_;
};

RosMapBridge::RosMapBridge(QObject *parent) : QObject(parent) {}

RosMapBridge::~RosMapBridge()
{
    if (executor_) executor_->cancel();
    if (spinThread_.joinable()) spinThread_.join();
}

void RosMapBridge::start()
{
    if (node_) return;
    node_ = std::make_shared<BridgeNode>(this);
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spinThread_ = std::thread([this]() { executor_->spin(); });
}

QString RosMapBridge::robotNamespace() const
{
    if (!node_) return QStringLiteral("robot_1");
    const QString value = QString::fromStdString(node_->get_namespace());
    return value.startsWith('/') ? value.mid(1) : value;
}

bool RosMapBridge::simulationMode() const
{
    return node_ && node_->get_parameter("simulation_mode").as_bool();
}

QString RosMapBridge::navigationParamsFile() const
{
    return node_ ? QString::fromStdString(node_->get_parameter("navigation_params_file").as_string()) : QString();
}

bool RosMapBridge::publishInitialPose(double x, double y, double z, double yawRadians)
{
    return node_ && node_->publishInitialPose(x, y, z, yawRadians);
}

void RosMapBridge::forwardMap(const QImage &image, double resolution, double originX, double originY, const QString &frame)
{
    emit occupancyMapReceived(image, resolution, originX, originY, frame);
}

void RosMapBridge::forwardPose(double x, double y, double yaw, const QString &frame)
{
    emit robotPoseReceived(x, y, yaw, frame);
}

void RosMapBridge::forwardLog(const QString &node, int level, const QString &message)
{
    emit rosLogReceived(node, level, message);
}
