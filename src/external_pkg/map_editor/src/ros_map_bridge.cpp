#include "ros_map_bridge.hpp"

#include <QMetaObject>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>

class RosMapBridge::BridgeNode : public rclcpp::Node
{
public:
    explicit BridgeNode(RosMapBridge *owner)
        : rclcpp::Node("map_editor_ros_bridge"), owner_(owner)
    {
        const auto mapTopic = declare_parameter<std::string>("map_topic", "slam/occupancy_grid");
        const auto staticMapTopic = declare_parameter<std::string>("static_map_topic", "map");
        const auto poseTopic = declare_parameter<std::string>("pose_topic", "slam/map_pose");
        const auto resolveTopic = [this](const std::string &topic) {
            if (!topic.empty() && topic.front() == '/') return topic;
            const std::string ns = get_namespace();
            return (ns == "/" ? std::string("/") : ns + "/") + topic;
        };
        const auto mapTopicResolved = resolveTopic(mapTopic);
        const auto staticMapTopicResolved = resolveTopic(staticMapTopic);
        const auto poseTopicResolved = resolveTopic(poseTopic);
        declare_parameter<bool>("diagnostics_enabled", false);
        const auto diagnosticsTopic = declare_parameter<std::string>(
            "diagnostics_topic", "slam/map_editor_diagnostics");
        diagnosticsPub_ = create_publisher<std_msgs::msg::String>(diagnosticsTopic, 50);
        declare_parameter<bool>("simulation_mode", false);
        declare_parameter<std::string>("navigation_params_file", "");
        auto mapCallback = [this](const std::string &source, bool isStaticMap,
                                  nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
                const auto callbackStart = std::chrono::steady_clock::now();
                const int64_t callbackRosNs = now().nanoseconds();
                const int64_t callbackMonotonicNs = monotonicNowNs();
                ++mapSequences_[source];
                if (msg->info.width == 0 || msg->info.height == 0 || msg->info.resolution <= 0.0 ||
                    msg->data.size() != static_cast<size_t>(msg->info.width) * msg->info.height) {
                    publishMapDiagnostic(source, *msg, false, 0.0,
                                         callbackRosNs, callbackMonotonicNs);
                    return;
                }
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
                const auto &originQ = msg->info.origin.orientation;
                const double originYaw = std::atan2(
                    2.0 * (originQ.w * originQ.z + originQ.x * originQ.y),
                    1.0 - 2.0 * (originQ.y * originQ.y + originQ.z * originQ.z));
                const QString frame = QString::fromStdString(msg->header.frame_id);
                QMetaObject::invokeMethod(owner_, [owner = owner_, image = std::move(image), resolution, ox, oy, originYaw, frame, isStaticMap]() {
                    owner->forwardMap(image, resolution, ox, oy, originYaw, frame, isStaticMap);
                }, Qt::QueuedConnection);
                const double conversionMs = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - callbackStart).count();
                publishMapDiagnostic(source, *msg, true, conversionMs,
                                     callbackRosNs, callbackMonotonicNs);
            };
        mapSub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            mapTopic, rclcpp::QoS(1).reliable().transient_local(),
            [mapCallback, mapTopicResolved](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
                mapCallback(mapTopicResolved, false, std::move(msg));
            });
        if (staticMapTopic != mapTopic)
            staticMapSub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
                staticMapTopic, rclcpp::QoS(1).reliable().transient_local(),
                    [mapCallback, staticMapTopicResolved](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
                    mapCallback(staticMapTopicResolved, true, std::move(msg));
                });
        globalCostmapSub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "global_costmap/costmap", rclcpp::QoS(1).reliable().transient_local(),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
                if (msg->info.width == 0 || msg->info.height == 0 || msg->info.resolution <= 0.0 ||
                    msg->data.size() != static_cast<size_t>(msg->info.width) * msg->info.height ||
                    msg->data.size() > 64000000 ||
                    msg->data.size() > static_cast<size_t>(std::numeric_limits<int>::max()))
                    return;
                QByteArray data;
                data.resize(static_cast<int>(msg->data.size()));
                std::memcpy(data.data(), msg->data.data(), msg->data.size());
                const auto &q = msg->info.origin.orientation;
                const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                              1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                const int width = static_cast<int>(msg->info.width);
                const int height = static_cast<int>(msg->info.height);
                const double resolution = msg->info.resolution;
                const double ox = msg->info.origin.position.x;
                const double oy = msg->info.origin.position.y;
                const QString frame = QString::fromStdString(msg->header.frame_id);
                QMetaObject::invokeMethod(owner_, [owner = owner_, width, height, resolution, ox, oy, yaw,
                                                   data = std::move(data), frame]() {
                    owner->forwardCostmap(width, height, resolution, ox, oy, yaw, data, frame);
                }, Qt::QueuedConnection);
            });
        poseSub_ = create_subscription<nav_msgs::msg::Odometry>(
            poseTopic, rclcpp::SensorDataQoS(),
            [this, poseTopicResolved](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
                publishPoseDiagnostic("odometry_pose_layer", poseTopicResolved, *msg,
                                      now().nanoseconds(), monotonicNowNs());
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
        // Both callbacks are in the default mutually exclusive callback group.
        backendStatusSub_ = create_subscription<std_msgs::msg::String>(
            "backend_status", rclcpp::QoS(1).reliable().transient_local(),
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
                const QString next = QString::fromStdString(msg->data);
                if (next == backendStatus_) return;
                backendStatus_ = next;
                publishBackendSnapshot(true);
            });
        backendStatusTimer_ = create_wall_timer(std::chrono::seconds(1), [this] {
            publishBackendSnapshot(false);
        });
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
        poseCallbackGroup_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        poseTimer_ = create_wall_timer(std::chrono::milliseconds(33), [this]() {
            const auto lookupStart = std::chrono::steady_clock::now();
            try {
                const auto transform = tfBuffer_->lookupTransform(mapFrame_, baseFrame_, tf2::TimePointZero);
                const double lookupMs = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - lookupStart).count();
                publishTfPoseDiagnostic(transform, lookupMs, "ok");
                const auto &q = transform.transform.rotation;
                const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                              1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                const double x = transform.transform.translation.x;
                const double y = transform.transform.translation.y;
                const QString frame = QString::fromStdString(mapFrame_);
                QMetaObject::invokeMethod(owner_, [owner = owner_, x, y, yaw, frame]() {
                    owner->forwardPose(x, y, yaw, frame);
                    owner->forwardLocalizationPose(x, y, yaw, frame);
                }, Qt::QueuedConnection);
            } catch (const tf2::TransformException &error) {
                if (diagnosticsEnabled()) {
                    std_msgs::msg::String event;
                    std::ostringstream out;
                    out << "{\"event\":\"map_editor_pose_tf_lookup\",\"result\":\"failed\","
                        << "\"target_frame\":\"" << jsonEscape(mapFrame_)
                        << "\",\"source_frame\":\"" << jsonEscape(baseFrame_)
                        << "\",\"latest_tf_query\":true,\"failure_reason\":\""
                        << jsonEscape(error.what()) << "\",\"ros_time_ns\":"
                        << now().nanoseconds() << ",\"monotonic_time_ns\":" << monotonicNowNs() << '}';
                    event.data = out.str();
                    diagnosticsPub_->publish(event);
                }
                // The selected navigation stack may not be running yet.
            }
        }, poseCallbackGroup_);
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
    void publishBackendSnapshot(bool event)
    {
        const int publishers = static_cast<int>(backendStatusSub_->get_publisher_count());
        const bool initialPoseReady = initialPosePub_->get_subscription_count() > 0;
        bool amclReady = false;
        for (const auto &endpoint : get_subscriptions_info_by_topic(initialPosePub_->get_topic_name())) {
            if (endpoint.node_name() == "amcl") { amclReady = initialPoseReady; break; }
        }
        if (publishers != 1) backendStatus_.clear();
        const QString status = backendStatus_;
        QMetaObject::invokeMethod(owner_, [owner = owner_, status, publishers, initialPoseReady, amclReady, event]() {
            owner->forwardBackendStatus(status, publishers, initialPoseReady, amclReady, event);
        }, Qt::QueuedConnection);
    }

    static int64_t monotonicNowNs()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static int64_t stampNs(const builtin_interfaces::msg::Time &stamp)
    {
        return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    }

    bool diagnosticsEnabled() const
    {
        return get_parameter("diagnostics_enabled").as_bool();
    }

    static std::string jsonEscape(const std::string &value)
    {
        std::ostringstream out;
        for (const unsigned char ch : value) {
            if (ch == '"' || ch == '\\') out << '\\' << static_cast<char>(ch);
            else if (ch == '\n') out << "\\n";
            else if (ch == '\r') out << "\\r";
            else if (ch == '\t') out << "\\t";
            else if (ch >= 0x20) out << static_cast<char>(ch);
        }
        return out.str();
    }

    void publishMapDiagnostic(const std::string &source,
                              const nav_msgs::msg::OccupancyGrid &msg,
                              bool valid, double conversionMs,
                              int64_t callbackRosNs, int64_t callbackMonotonicNs)
    {
        if (!diagnosticsEnabled()) return;
        const auto &origin = msg.info.origin;
        const auto &q = origin.orientation;
        std_msgs::msg::String event;
        std::ostringstream out;
        out << std::setprecision(12)
            << "{\"event\":\"map_editor_map_received\",\"topic\":\"" << jsonEscape(source)
            << "\",\"valid\":" << (valid ? "true" : "false")
            << ",\"map_stamp_ns\":" << stampNs(msg.header.stamp)
            << ",\"map_frame\":\"" << jsonEscape(msg.header.frame_id)
            << "\",\"receive_ros_ns\":" << callbackRosNs
            << ",\"receive_monotonic_ns\":" << callbackMonotonicNs
            << ",\"local_map_sequence\":" << mapSequences_[source]
            << ",\"resolution_m\":" << msg.info.resolution
            << ",\"width_cells\":" << msg.info.width
            << ",\"height_cells\":" << msg.info.height
            << ",\"origin_xyz\":[" << origin.position.x << ',' << origin.position.y << ','
            << origin.position.z << "],\"origin_xyzw\":[" << q.x << ',' << q.y << ','
            << q.z << ',' << q.w << ']'
            << ",\"layer_update\":\"full_image_replacement\",\"mixed_map_versions\":false"
            << ",\"image_conversion_ms\":" << conversionMs
            << ",\"view_applies_origin_rotation\":true,\"extra_map_transform\":false}";
        event.data = out.str();
        diagnosticsPub_->publish(event);
    }

    void publishPoseDiagnostic(const char *kind, const std::string &source,
                               const nav_msgs::msg::Odometry &msg,
                               int64_t callbackRosNs, int64_t callbackMonotonicNs)
    {
        if (!diagnosticsEnabled()) return;
        const auto &p = msg.pose.pose.position;
        const auto &q = msg.pose.pose.orientation;
        std_msgs::msg::String event;
        std::ostringstream out;
        out << std::setprecision(12)
            << "{\"event\":\"map_editor_pose_received\",\"pose_source\":\"" << kind
            << "\",\"topic\":\"" << jsonEscape(source)
            << "\",\"message_stamp_ns\":" << stampNs(msg.header.stamp)
            << ",\"receive_ros_ns\":" << callbackRosNs
            << ",\"receive_monotonic_ns\":" << callbackMonotonicNs
            << ",\"frame_id\":\"" << jsonEscape(msg.header.frame_id)
            << "\",\"position_xyz\":[" << p.x << ',' << p.y << ',' << p.z
            << "],\"orientation_xyzw\":[" << q.x << ',' << q.y << ',' << q.z << ',' << q.w
            << "],\"time_basis\":\"odometry_message_stamp\"}";
        event.data = out.str();
        diagnosticsPub_->publish(event);
    }

    void publishTfPoseDiagnostic(const geometry_msgs::msg::TransformStamped &tf,
                                 double lookupMs, const char *result)
    {
        if (!diagnosticsEnabled()) return;
        const auto &t = tf.transform.translation;
        const auto &q = tf.transform.rotation;
        std_msgs::msg::String event;
        std::ostringstream out;
        out << std::setprecision(12)
            << "{\"event\":\"map_editor_pose_tf_lookup\",\"result\":\"" << result
            << "\",\"target_frame\":\"" << jsonEscape(tf.header.frame_id)
            << "\",\"source_frame\":\"" << jsonEscape(tf.child_frame_id)
            << "\",\"latest_tf_query\":true,\"query_stamp_ns\":0"
            << ",\"returned_stamp_ns\":" << stampNs(tf.header.stamp)
            << ",\"lookup_ms\":" << lookupMs
            << ",\"translation_xyz\":[" << t.x << ',' << t.y << ',' << t.z
            << "],\"rotation_xyzw\":[" << q.x << ',' << q.y << ',' << q.z << ',' << q.w
            << "],\"receive_ros_ns\":" << now().nanoseconds()
            << ",\"receive_monotonic_ns\":" << monotonicNowNs()
            << ",\"time_basis\":\"latest_tf_returned_stamp\"}";
        event.data = out.str();
        diagnosticsPub_->publish(event);
    }

    RosMapBridge *owner_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr mapSub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr staticMapSub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr globalCostmapSub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr poseSub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialPosePub_;
    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr logSub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr backendStatusSub_;
    rclcpp::TimerBase::SharedPtr backendStatusTimer_;
    QString backendStatus_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnosticsPub_;
    std::string mapFrame_, baseFrame_;
    std::map<std::string, uint64_t> mapSequences_;
    std::shared_ptr<tf2_ros::Buffer> tfBuffer_;
    std::shared_ptr<tf2_ros::TransformListener> tfListener_;
    rclcpp::CallbackGroup::SharedPtr poseCallbackGroup_;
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
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
        rclcpp::ExecutorOptions(), 2);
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

void RosMapBridge::forwardMap(const QImage &image, double resolution, double originX, double originY,
                              double originYaw, const QString &frame, bool staticMap)
{
    if (staticMap)
        emit staticMapReceived(image, resolution, originX, originY, originYaw, frame);
    else
        emit occupancyMapReceived(image, resolution, originX, originY, originYaw, frame);
}

void RosMapBridge::forwardPose(double x, double y, double yaw, const QString &frame)
{
    emit robotPoseReceived(x, y, yaw, frame);
}

void RosMapBridge::forwardLocalizationPose(double x, double y, double yaw, const QString &frame)
{
    emit localizationPoseReceived(x, y, yaw, frame);
}

void RosMapBridge::forwardCostmap(int width, int height, double resolution, double originX, double originY,
                                  double originYaw, const QByteArray &data, const QString &frame)
{
    emit globalCostmapReceived(width, height, resolution, originX, originY, originYaw, data, frame);
}

void RosMapBridge::forwardLog(const QString &node, int level, const QString &message)
{
    emit rosLogReceived(node, level, message);
}

void RosMapBridge::forwardBackendStatus(const QString &status, int publishers, bool initialPoseReady,
                                        bool amclReady, bool event)
{
    emit backendStatusReceived(status, publishers, initialPoseReady, amclReady, event);
}
