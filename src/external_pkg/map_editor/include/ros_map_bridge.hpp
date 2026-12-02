#pragma once

#include <QObject>
#include <QImage>
#include <QString>
#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/log.hpp>

class RosMapBridge : public QObject
{
    Q_OBJECT
public:
    explicit RosMapBridge(QObject *parent = nullptr);
    ~RosMapBridge() override;
    void start();
    QString robotNamespace() const;
    bool simulationMode() const;
    QString navigationParamsFile() const;
    bool publishInitialPose(double x, double y, double z, double yawRadians);
    void forwardMap(const QImage &image, double resolution, double originX, double originY, const QString &frame);
    void forwardPose(double x, double y, double yaw, const QString &frame);
    void forwardLog(const QString &node, int level, const QString &message);

signals:
    void occupancyMapReceived(const QImage &image, double resolution, double originX, double originY, const QString &frame);
    void robotPoseReceived(double x, double y, double yaw, const QString &frame);
    void rosLogReceived(const QString &node, int level, const QString &message);

private:
    class BridgeNode;
    std::shared_ptr<BridgeNode> node_;
    rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
    std::thread spinThread_;
};
