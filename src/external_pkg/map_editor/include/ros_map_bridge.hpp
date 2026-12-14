#pragma once

#include <QObject>
#include <QByteArray>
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
    void forwardMap(const QImage &image, double resolution, double originX, double originY,
                    double originYaw, const QString &frame, bool staticMap = false);
    void forwardPose(double x, double y, double yaw, const QString &frame);
    void forwardLocalizationPose(double x, double y, double yaw, const QString &frame);
    void forwardCostmap(int width, int height, double resolution, double originX, double originY,
                        double originYaw, const QByteArray &data, const QString &frame);
    void forwardLog(const QString &node, int level, const QString &message);
    void forwardBackendStatus(const QString &status, int publishers, bool initialPoseReady,
                              bool amclReady, bool event);

signals:
    void occupancyMapReceived(const QImage &image, double resolution, double originX, double originY,
                              double originYaw, const QString &frame);
    void staticMapReceived(const QImage &image, double resolution, double originX, double originY,
                           double originYaw, const QString &frame);
    void robotPoseReceived(double x, double y, double yaw, const QString &frame);
    void localizationPoseReceived(double x, double y, double yaw, const QString &frame);
    void globalCostmapReceived(int width, int height, double resolution, double originX, double originY,
                               double originYaw, const QByteArray &data, const QString &frame);
    void rosLogReceived(const QString &node, int level, const QString &message);
    void backendStatusReceived(const QString &status, int publishers, bool initialPoseReady,
                               bool amclReady, bool event);

private:
    class BridgeNode;
    std::shared_ptr<BridgeNode> node_;
    rclcpp::executors::MultiThreadedExecutor::SharedPtr executor_;
    std::thread spinThread_;
};
