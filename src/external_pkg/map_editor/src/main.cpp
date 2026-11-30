/**
******************************************************************************
*
* @file       main.cpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      map_edit 程序入口，启动主窗口。
*
*****************************************************************************/

#include "MainWindow.hpp"

#include <QApplication>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>

#include <csignal>

namespace {
volatile std::sig_atomic_t shutdownRequested = 0;

void requestShutdown(int)
{
    shutdownRequested = 1;
}
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    QApplication app(argc, argv);
    QApplication::setApplicationName(QStringLiteral("map_edit"));
    QApplication::setOrganizationName(QStringLiteral("ros_map_edit"));
    // ROS launch sends SIGINT/SIGTERM to this process. Route both through
    // MainWindow destruction so its navigation process groups are stopped.
    std::signal(SIGINT, requestShutdown);
    std::signal(SIGTERM, requestShutdown);

    int result = 0;
    {
        MainWindow w;
        QTimer shutdownTimer;
        QObject::connect(&shutdownTimer, &QTimer::timeout, &app, [&app, &w] {
            if (shutdownRequested) {
                w.close();
                app.quit();
            }
        });
        shutdownTimer.start(50);
        w.show();
        result = app.exec();
    }
    rclcpp::shutdown();
    return result;
}
