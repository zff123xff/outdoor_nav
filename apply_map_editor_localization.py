#!/usr/bin/env python3
"""Apply Map Editor backend_status UI integration to the five supplied source files."""
import argparse
import difflib
import pathlib
import shutil
import sys
from datetime import datetime


def replace(s, old, new):
    n = s.count(old)
    if n != 1:
        raise ValueError(f'Expected exactly one anchor, found {n}: {old[:160]!r}')
    return s.replace(old, new, 1)


def main_header(s):
    s = replace(s, '#include <QVector>', '#include <QVector>\n#include <QElapsedTimer>')
    s = replace(s, 'class QComboBox;', 'class QComboBox;\nclass QPushButton;')
    s = replace(s, '    bool initialPoseSelected_ = false;', '''    bool initialPoseSelected_ = false;
    QPushButton *sendInitialPoseButton_ = nullptr;
    QLabel *backendStatusLabel_ = nullptr;
    QLabel *initialPosePermissionLabel_ = nullptr;
    QLabel *initialPoseRequestLabel_ = nullptr;
    QString backendStatus_;
    int backendPublisherCount_ = 0;
    bool initialPoseSubscriberReady_ = false;
    bool amclInitialPoseReady_ = false;
    QElapsedTimer backendSnapshotClock_;
    QElapsedTimer initialPoseRequestClock_;
    bool initialPoseRequestPending_ = false;
    bool initialPoseTransportPending_ = false;
    QProcess *initialPoseProcess_ = nullptr;
    quint64 initialPoseRequestGeneration_ = 0;
    bool initialPoseRequestObserved_ = false;
    QString initialPoseRequestText_;
    void onBackendStatus(const QString &status, int publishers, bool initialPoseReady,
                         bool amclReady, bool event);
    void resetBackendStatus();
    void refreshLocalizationStatus();
    bool initialPoseAllowed() const;''')
    return s


def bridge_header(s):
    s = replace(s, '    void forwardLog(const QString &node, int level, const QString &message);', '''    void forwardLog(const QString &node, int level, const QString &message);
    void forwardBackendStatus(const QString &status, int publishers, bool initialPoseReady,
                              bool amclReady, bool event);''')
    s = replace(s, '    void rosLogReceived(const QString &node, int level, const QString &message);', '''    void rosLogReceived(const QString &node, int level, const QString &message);
    void backendStatusReceived(const QString &status, int publishers, bool initialPoseReady,
                               bool amclReady, bool event);''')
    return s


def bridge_cpp(s):
    s = replace(s, '''        logSub_ = create_subscription<rcl_interfaces::msg::Log>(''', '''        // Both callbacks are in the default mutually exclusive callback group.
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
        logSub_ = create_subscription<rcl_interfaces::msg::Log>(''')
    s = replace(s, '''private:
    static int64_t monotonicNowNs()''', '''private:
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

    static int64_t monotonicNowNs()''')
    s = replace(s, '    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr logSub_;', '''    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr logSub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr backendStatusSub_;
    rclcpp::TimerBase::SharedPtr backendStatusTimer_;
    QString backendStatus_;''')
    s += '''
void RosMapBridge::forwardBackendStatus(const QString &status, int publishers, bool initialPoseReady,
                                        bool amclReady, bool event)
{
    emit backendStatusReceived(status, publishers, initialPoseReady, amclReady, event);
}
'''
    return s


def telemetry(s):
    s = replace(s, 'from rcl_interfaces.msg import Log', 'from rcl_interfaces.msg import Log\nfrom std_msgs.msg import String')
    s = replace(s, "        self.create_subscription(Log, '/rosout', self.log_callback, QoSProfile(depth=100))", '''        self.create_subscription(Log, '/rosout', self.log_callback, QoSProfile(depth=100))
        self.backend_status = ''
        self.backend_status_topic = self.get_namespace().rstrip('/') + '/backend_status'
        self.initialpose_topic = self.get_namespace().rstrip('/') + '/initialpose'
        self.backend_status_sub = self.create_subscription(
            String, 'backend_status', self.backend_status_callback, map_qos)
        self.create_timer(1.0, self.backend_status_snapshot)''')
    s = replace(s, '    @staticmethod\n    def yaw_from_quaternion(q):', '''    def backend_status_callback(self, msg):
        if msg.data == self.backend_status:
            return
        self.backend_status = msg.data
        self.backend_status_snapshot(event=True)

    def backend_status_snapshot(self, event=False):
        publishers = self.count_publishers(self.backend_status_topic)
        initialpose_ready = self.count_subscribers(self.initialpose_topic) > 0
        amcl_ready = initialpose_ready and any(
            endpoint.node_name == 'amcl'
            for endpoint in self.get_subscriptions_info_by_topic(self.initialpose_topic))
        if publishers != 1:
            self.backend_status = ''
        emit(dict(kind='backend_status', status=self.backend_status,
                  publishers=publishers, initialpose_ready=initialpose_ready,
                  amcl_ready=amcl_ready, event=event))

    @staticmethod
    def yaw_from_quaternion(q):''')
    return s


SEND_HANDLER = r'''        const double x = initialX_->value(), y = initialY_->value(), z = initialZ_->value();
        const double yaw = initialYawRadians_;
        const bool amcl = backendPublisherCount_ == 0 && amclInitialPoseReady_;
        const quint64 generation = ++initialPoseRequestGeneration_;
        initialPoseRequestPending_ = !amcl;
        initialPoseTransportPending_ = true;
        initialPoseRequestObserved_ = false;
        initialPoseRequestClock_.start();
        initialPoseRequestText_ = tr("正在发送请求…");
        refreshLocalizationStatus();
        auto completed = [this, generation, amcl, x, y, z, yaw](bool sent, const QString &detail) {
            if (generation != initialPoseRequestGeneration_) return;
            initialPoseTransportPending_ = false;
            if (!sent) {
                // A transport failure is not proof that the backend did not receive the request.
                if (!initialPoseRequestObserved_) {
                    initialPoseRequestPending_ = false;
                    initialPoseRequestText_ = tr("发送未确认，请检查通信与后端状态");
                }
                appendOperationLog(tr("初始位姿发送未确认：%1").arg(detail.left(500)));
            } else {
                if (amcl) initialPoseRequestText_ = tr("已发送给 AMCL；不代表定位成功");
                else if (initialPoseRequestPending_ && !initialPoseRequestObserved_) {
                    initialPoseRequestClock_.restart();
                    initialPoseRequestText_ = tr("已发送，等待后端确认");
                }
                appendOperationLog(tr("已发送初始位姿 (%1, %2, %3) m，朝向 %4°")
                    .arg(x, 0, 'f', 3).arg(y, 0, 'f', 3).arg(z, 0, 'f', 3)
                    .arg(yaw * 180.0 / 3.141592653589793, 0, 'f', 1));
            }
            refreshLocalizationStatus();
        };
        if (!remoteMode()) {
            completed(rosBridge_->publishInitialPose(x, y, z, yaw), tr("本机 ROS 发布检查"));
            return;
        }
        if (!requireRemoteConnection()) {
            completed(false, tr("SSH 未连接"));
            return;
        }
        const QString frame = currentMapFrame();
        const QString payload = QStringLiteral("{header: {frame_id: '%1'}, pose: {pose: {position: {x: %2, y: %3, z: %4}, orientation: {z: %5, w: %6}}, covariance: [%7]}}")
            .arg(frame).arg(x, 0, 'g', 16).arg(y, 0, 'g', 16).arg(z, 0, 'g', 16)
            .arg(std::sin(yaw / 2.0), 0, 'g', 16).arg(std::cos(yaw / 2.0), 0, 'g', 16)
            .arg([] {
                QStringList values;
                for (int i = 0; i < 36; ++i)
                    values << QString::number(i == 0 || i == 7 || i == 14 ? 0.0625 :
                                              i == 21 || i == 28 ? 0.01 : i == 35 ? 0.0676 : 0.0);
                return values.join(QStringLiteral(", "));
            }());
        auto *request = new QProcess(this);
        initialPoseProcess_ = request;
        auto *timeout = new QTimer(request);
        timeout->setSingleShot(true);
        auto finish = [this, request, timeout, completed](bool success, const QString &detail) {
            if (request->property("initialPoseFinished").toBool()) return;
            request->setProperty("initialPoseFinished", true);
            timeout->stop();
            if (initialPoseProcess_ == request) initialPoseProcess_ = nullptr;
            completed(success, detail);
            if (request->state() != QProcess::NotRunning) request->kill();
            request->deleteLater();
        };
        connect(request, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
                [request, finish](int code, QProcess::ExitStatus status) {
            finish(status == QProcess::NormalExit && code == 0,
                   QString::fromUtf8(request->readAllStandardError()).trimmed());
        });
        connect(request, &QProcess::errorOccurred, this, [request, finish](QProcess::ProcessError error) {
            if (error == QProcess::FailedToStart) finish(false, request->errorString());
        });
        connect(timeout, &QTimer::timeout, this, [finish] {
            finish(false, tr("SSH 初始位姿发布超时；远端是否已收到未知"));
        });
        const QString topic = QStringLiteral("/") + frame.left(frame.size() - 3) + QStringLiteral("initialpose");
        // Reuse the same SSH ROS environment as other map editor operations.
        timeout->start(10000);
        startRosProcess(request, {QStringLiteral("topic"), QStringLiteral("pub"), QStringLiteral("--once"),
            topic, QStringLiteral("geometry_msgs/msg/PoseWithCovarianceStamped"), payload});
'''

def window_cpp(s):
    s = replace(s, '    rosBridge_->start();', '''    connect(rosBridge_, &RosMapBridge::backendStatusReceived, this,
            [this](const QString &status, int publishers, bool initialPoseReady, bool amclReady, bool event) {
        if (!remoteMode()) onBackendStatus(status, publishers, initialPoseReady, amclReady, event);
    });
    rosBridge_->start();''')
    s = replace(s, '''        localizationPoseTimeMs_ = 0;
        localizationFrame_.clear();
        liveMapReceiptTimeMs_ = 0;''', '''        resetBackendStatus();
        localizationPoseTimeMs_ = 0;
        localizationFrame_.clear();
        liveMapReceiptTimeMs_ = 0;''')
    s = replace(s, '''            remoteConnected_ = false;
            localizationPoseTimeMs_ = 0;''', '''            remoteConnected_ = false;
            resetBackendStatus();
            localizationPoseTimeMs_ = 0;''')
    s = replace(s, '''    auto *sendInitialPose = new QPushButton(tr("发送初始位姿"));
    initialPoseForm->addRow(sendInitialPose);''', '''    backendStatusLabel_ = new QLabel(tr("等待后端状态"));
    initialPosePermissionLabel_ = new QLabel(tr("暂不可发送"));
    initialPoseRequestLabel_ = new QLabel(tr("尚未发送定位请求"));
    for (auto *label : {backendStatusLabel_, initialPosePermissionLabel_, initialPoseRequestLabel_}) {
        label->setWordWrap(true);
        label->setTextFormat(Qt::PlainText);
    }
    initialPoseForm->addRow(tr("定位状态"), backendStatusLabel_);
    initialPoseForm->addRow(tr("请求权限"), initialPosePermissionLabel_);
    initialPoseForm->addRow(tr("本次请求"), initialPoseRequestLabel_);
    sendInitialPoseButton_ = new QPushButton(tr("发送初始位姿"));
    sendInitialPoseButton_->setEnabled(false);
    initialPoseForm->addRow(sendInitialPoseButton_);
    auto *localizationStatusTimer = new QTimer(this);
    connect(localizationStatusTimer, &QTimer::timeout, this, &MainWindow::refreshLocalizationStatus);
    localizationStatusTimer->start(250);''')
    s = replace(s, '''        initialPoseSelected_ = false;
    });
    auto updateInitialMarker''', '''        initialPoseSelected_ = false;
        refreshLocalizationStatus();
    });
    auto updateInitialMarker''')
    s = replace(s, '''        view_->setInitialPoseMarker(x, y, yaw);
        appendOperationLog''', '''        view_->setInitialPoseMarker(x, y, yaw);
        refreshLocalizationStatus();
        appendOperationLog''')
    s = replace(s, '''    connect(sendInitialPose, &QPushButton::clicked, this, [this] {''', '''    connect(sendInitialPoseButton_, &QPushButton::clicked, this, [this] {
        if (!initialPoseAllowed()) {
            appendOperationLog(tr("定位请求未发送：后端状态或通信条件不允许"));
            refreshLocalizationStatus();
            return;
        }''')
    s = replace(s, '''        bool sent = false;
        if (remoteMode() && requireRemoteConnection()) {''', '''        // Lock repeated clicks before transport. A published message is not a
        // successful relocalization, and an old committed state is not an ACK.
        initialPoseRequestPending_ = true;
        initialPoseRequestObserved_ = false;
        initialPoseRequestClock_.start();
        initialPoseRequestText_ = tr("正在发送请求…");
        refreshLocalizationStatus();
        bool sent = false;
        if (remoteMode() && requireRemoteConnection()) {''')
    s = replace(s, '''        if (!sent) {
            appendOperationLog(tr("初始位姿未发送：请先启动建图或导航，等待定位节点订阅 initialpose"));
            return;
        }
        appendOperationLog(tr("已发送初始位姿''', '''        if (!sent) {
            initialPoseRequestPending_ = false;
            initialPoseRequestObserved_ = false;
            initialPoseRequestText_ = tr("发送未确认，请检查通信与订阅者");
            refreshLocalizationStatus();
            appendOperationLog(tr("初始位姿发送未确认：请检查定位节点及通信"));
            return;
        }
        if (backendPublisherCount_ == 0 && amclInitialPoseReady_) {
            initialPoseRequestPending_ = false;
            initialPoseRequestText_ = tr("已发送给 AMCL；不代表定位成功");
        } else if (initialPoseRequestPending_ && !initialPoseRequestObserved_) {
            initialPoseRequestClock_.restart();
            initialPoseRequestText_ = tr("已发送，等待后端确认");
        }
        refreshLocalizationStatus();
        appendOperationLog(tr("已发送初始位姿''')
    s = replace(s, '''    localizationPoseTimeMs_ = 0;
    localizationFrame_.clear();
    liveMapReceiptTimeMs_ = 0;
    globalCostmap_ = CostmapSnapshot{};
    remoteConnected_ = true;''', '''    resetBackendStatus();
    localizationPoseTimeMs_ = 0;
    localizationFrame_.clear();
    liveMapReceiptTimeMs_ = 0;
    globalCostmap_ = CostmapSnapshot{};
    remoteConnected_ = true;''')
    s = replace(s, '''        remoteConnected_ = false;
        remoteStatus_->setText(tr("数据流已断开"));''', '''        remoteConnected_ = false;
        resetBackendStatus();
        remoteStatus_->setText(tr("数据流已断开"));''')
    s = replace(s, '''        const QString kind = object.value(QStringLiteral("kind")).toString();
        if (kind == QLatin1String("map")) {''', '''        const QString kind = object.value(QStringLiteral("kind")).toString();
        if (kind == QLatin1String("backend_status")) {
            if (remoteMode() && remoteConnected_)
                onBackendStatus(object.value(QStringLiteral("status")).toString(),
                    object.value(QStringLiteral("publishers")).toInt(),
                    object.value(QStringLiteral("initialpose_ready")).toBool(),
                    object.value(QStringLiteral("amcl_ready")).toBool(),
                    object.value(QStringLiteral("event")).toBool());
        } else if (kind == QLatin1String("map")) {''')
    s = replace(s, '''QString MainWindow::currentMapFrame() const''', '''bool MainWindow::initialPoseAllowed() const
{
    if (!initialPoseSelected_ || initialPoseRequestPending_ ||
        (remoteMode() && !remoteConnected_) || !backendSnapshotClock_.isValid() ||
        backendSnapshotClock_.elapsed() > 3500 || !initialPoseSubscriberReady_)
        return false;
    // Preserve the AMCL path when the lidar backend is not running.
    if (backendPublisherCount_ == 0) return amclInitialPoseReady_;
    if (backendPublisherCount_ != 1) return false;
    return backendStatus_ == QLatin1String("waiting_initialpose") ||
           backendStatus_ == QLatin1String("localization_committed") ||
           backendStatus_ == QLatin1String("localization_failed") ||
           backendStatus_ == QLatin1String("localization_rejected") ||
           backendStatus_ == QLatin1String("localization_rejected_initialpose_range");
}

void MainWindow::resetBackendStatus()
{
    backendStatus_.clear();
    backendPublisherCount_ = 0;
    initialPoseSubscriberReady_ = false;
    amclInitialPoseReady_ = false;
    backendSnapshotClock_.invalidate();
    if (initialPoseRequestPending_)
        initialPoseRequestText_ = tr("通信或连接已变化，本次结果未确认");
    else
        initialPoseRequestText_.clear();
    initialPoseRequestPending_ = false;
    initialPoseRequestObserved_ = false;
    initialPoseRequestClock_.invalidate();
    refreshLocalizationStatus();
}

void MainWindow::onBackendStatus(const QString &status, int publishers,
                                 bool initialPoseReady, bool amclReady, bool event)
{
    const QString previous = backendStatus_;
    const int previousPublishers = backendPublisherCount_;
    backendSnapshotClock_.start();
    backendPublisherCount_ = publishers;
    initialPoseSubscriberReady_ = initialPoseReady;
    amclInitialPoseReady_ = amclReady;
    backendStatus_ = publishers == 1 ? status : QString();
    if (previous != backendStatus_ || previousPublishers != publishers) {
        appendOperationLog(tr("定位后端状态：%1（发布者 %2）")
            .arg(backendStatus_.isEmpty() ? tr("未知") : backendStatus_).arg(publishers));
    }
    if (initialPoseRequestPending_) {
        if (publishers != 1 || backendStatus_.isEmpty() || backendStatus_ == QLatin1String("waiting_map")) {
            initialPoseRequestPending_ = false;
            initialPoseRequestText_ = tr("后端状态中断，本次请求结果未确认");
        } else if (backendStatus_ == QLatin1String("relocalization_in_progress")) {
            // A new ROS event is preferred; a changed snapshot is also a useful
            // observation, but this String protocol has no request correlation.
            if (event || previous != backendStatus_) initialPoseRequestObserved_ = true;
            if (initialPoseRequestObserved_)
                initialPoseRequestText_ = tr("后端正在重定位（无请求 ID）");
        } else if (initialPoseRequestObserved_ &&
                   backendStatus_ == QLatin1String("localization_committed")) {
            initialPoseRequestPending_ = false;
            initialPoseRequestText_ = tr("后端已提交定位（无请求 ID）");
        } else if (initialPoseRequestObserved_ &&
                   backendStatus_ == QLatin1String("localization_failed")) {
            initialPoseRequestPending_ = false;
            initialPoseRequestText_ = tr("后端报告定位失败（无请求 ID）");
        }
    }
    refreshLocalizationStatus();
}

void MainWindow::refreshLocalizationStatus()
{
    if (!backendStatusLabel_ || !initialPosePermissionLabel_ || !initialPoseRequestLabel_ || !sendInitialPoseButton_)
        return;
    const bool transportFresh = (!remoteMode() || remoteConnected_) &&
        backendSnapshotClock_.isValid() && backendSnapshotClock_.elapsed() <= 3500;
    if (initialPoseRequestPending_ && (!transportFresh ||
        (!initialPoseRequestObserved_ && initialPoseRequestClock_.isValid() && initialPoseRequestClock_.elapsed() > 5000))) {
        initialPoseRequestPending_ = false;
        initialPoseRequestText_ = tr("未确认本次请求结果；请检查后端状态与日志");
    }
    // A backend terminal state can be missed by a depth-1 status topic. Do not
    // leave the GUI locked indefinitely after the backend leaves in-progress.
    if (initialPoseRequestPending_ && initialPoseRequestObserved_ &&
        backendStatus_ != QLatin1String("relocalization_in_progress")) {
        initialPoseRequestPending_ = false;
        initialPoseRequestText_ = tr("重定位状态已变化，最终结果未确认");
    }
    QString text = tr("等待后端状态");
    QString color = QStringLiteral("#666666");
    if (!transportFresh) text = tr("状态流未连接或已超时");
    else if (backendPublisherCount_ > 1) text = tr("多个 backend_status 发布者，状态不可信");
    else if (backendPublisherCount_ == 0 && amclInitialPoseReady_) text = tr("AMCL 模式（无 LIO 后端状态）");
    else if (backendPublisherCount_ == 0) text = tr("LIO 后端未在线");
    else if (backendStatus_ == QLatin1String("waiting_map")) text = tr("等待地图加载");
    else if (backendStatus_ == QLatin1String("waiting_initialpose")) { text = tr("等待初始位姿"); color = QStringLiteral("#177245"); }
    else if (backendStatus_ == QLatin1String("relocalization_in_progress")) { text = tr("正在重定位"); color = QStringLiteral("#a35b00"); }
    else if (backendStatus_ == QLatin1String("localization_committed")) { text = tr("定位已提交（最近状态）"); color = QStringLiteral("#177245"); }
    else if (backendStatus_ == QLatin1String("localization_failed")) { text = tr("定位失败"); color = QStringLiteral("#b42318"); }
    else if (backendStatus_ == QLatin1String("localization_rejected")) { text = tr("本次匹配被拒绝；旧修正可能仍保留"); color = QStringLiteral("#a35b00"); }
    else if (backendStatus_ == QLatin1String("localization_rejected_initialpose_range")) { text = tr("匹配超出初始位姿范围"); color = QStringLiteral("#a35b00"); }
    else if (backendStatus_ == QLatin1String("mapping_new")) text = tr("新建地图");
    else if (backendStatus_ == QLatin1String("map_saved")) text = tr("地图已保存");
    else if (!backendStatus_.isEmpty()) text = tr("未知状态：%1").arg(backendStatus_);
    backendStatusLabel_->setText(text);
    backendStatusLabel_->setStyleSheet(QStringLiteral("color:%1; font-weight:600;").arg(color));
    backendStatusLabel_->setToolTip(tr("backend_status 最近状态：%1；不是定位健康心跳").arg(backendStatus_));
    const bool allowed = initialPoseAllowed();
    QString permission;
    if (allowed) permission = tr("允许发送");
    else if (!transportFresh) permission = tr("等待通信状态");
    else if (initialPoseRequestPending_ || backendStatus_ == QLatin1String("relocalization_in_progress")) permission = tr("请求处理中，禁止重复发送");
    else if (!initialPoseSubscriberReady_) permission = tr("initialpose 尚无订阅者");
    else if (!initialPoseSelected_) permission = tr("请先选取初始位姿");
    else permission = tr("当前后端状态不允许发送");
    initialPosePermissionLabel_->setText(permission);
    initialPosePermissionLabel_->setStyleSheet(allowed ? QStringLiteral("color:#177245;") : QStringLiteral("color:#666666;"));
    initialPoseRequestLabel_->setText(initialPoseRequestText_.isEmpty() ? tr("尚未发送定位请求") : initialPoseRequestText_);
    sendInitialPoseButton_->setEnabled(allowed);
}

QString MainWindow::currentMapFrame() const''')
    # Send the SSH command asynchronously; status callbacks and the watchdog
    # must keep running while ros2 topic pub is waiting for its subscriber.
    start = s.index('        // Lock repeated clicks before transport.')
    end = s.index('    });\n    operatorLayout->addWidget(initialPoseGroup);', start)
    s = s[:start] + SEND_HANDLER + s[end:]
    s = replace(s, 'if (!initialPoseSelected_ || initialPoseRequestPending_ ||',
        'if (!initialPoseSelected_ || initialPoseRequestPending_ || initialPoseTransportPending_ ||')
    s = replace(s, '    if (backendPublisherCount_ != 1) return false;',
        '    if (backendPublisherCount_ != 1 || amclInitialPoseReady_) return false;')
    s = replace(s, '    backendSnapshotClock_.invalidate();\n    if (initialPoseRequestPending_)',
        '    backendSnapshotClock_.invalidate();\n    ++initialPoseRequestGeneration_;\n    if (initialPoseProcess_) {\n        auto *process = initialPoseProcess_;\n        initialPoseProcess_ = nullptr;\n        process->kill();\n    }\n    if (initialPoseRequestPending_ || initialPoseTransportPending_)')
    s = replace(s, '    initialPoseRequestPending_ = false;\n    initialPoseRequestObserved_ = false;\n    initialPoseRequestClock_.invalidate();',
        '    initialPoseRequestPending_ = false;\n    initialPoseTransportPending_ = false;\n    initialPoseRequestObserved_ = false;\n    initialPoseRequestClock_.invalidate();')
    s = replace(s, '(!initialPoseRequestObserved_ && initialPoseRequestClock_.isValid()',
        '(!initialPoseTransportPending_ && !initialPoseRequestObserved_ && initialPoseRequestClock_.isValid()')
    s = replace(s, 'else if (initialPoseRequestPending_ || backendStatus_ == QLatin1String("relocalization_in_progress"))',
        'else if (initialPoseTransportPending_ || initialPoseRequestPending_ || backendStatus_ == QLatin1String("relocalization_in_progress"))')
    s = replace(s, 'else if (!initialPoseSubscriberReady_) permission',
        'else if (backendPublisherCount_ == 1 && amclInitialPoseReady_) permission = tr("LIO 与 AMCL 同时订阅，禁止发送");\n    else if (!initialPoseSubscriberReady_) permission')
    s = replace(s, 'MainWindow::~MainWindow()\n{',
        'MainWindow::~MainWindow()\n{\n    ++initialPoseRequestGeneration_;\n    if (initialPoseProcess_) {\n        initialPoseProcess_->disconnect(this);\n        initialPoseProcess_->kill();\n        initialPoseProcess_->waitForFinished(1000);\n        initialPoseProcess_ = nullptr;\n    }')
    s = replace(s, 'else if (!initialPoseSelected_) permission = tr("请先选取初始位姿");',
        '''else if (!initialPoseSelected_ && ((backendPublisherCount_ == 0 && amclInitialPoseReady_) ||
        (backendPublisherCount_ == 1 && !amclInitialPoseReady_ &&
         (backendStatus_ == QLatin1String("waiting_initialpose") ||
          backendStatus_ == QLatin1String("localization_committed") ||
          backendStatus_ == QLatin1String("localization_failed") ||
          backendStatus_ == QLatin1String("localization_rejected") ||
          backendStatus_ == QLatin1String("localization_rejected_initialpose_range")))))
        permission = tr("后端允许提交；请先选取初始位姿");''')
    return s


PATCHERS = {'MainWindow.cpp': window_cpp, 'MainWindow.hpp': main_header,
            'ros_map_bridge.cpp': bridge_cpp, 'ros_map_bridge.hpp': bridge_header,
            'remote_telemetry.py': telemetry}


def locate(root, name):
    matches = [p for p in root.rglob(name) if p.is_file() and not any(
        part in {'build', 'install', 'log', '.git', '__pycache__'} or part.startswith('.localization_backup_')
        for part in p.relative_to(root).parts)]
    if len(matches) != 1:
        raise ValueError(f'{name}: expected one file in {root}, found {matches}')
    return matches[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('package_dir', type=pathlib.Path, help='map_editor source package directory')
    parser.add_argument('--apply', action='store_true', help='write changes; default prints unified diff only')
    args = parser.parse_args()
    root = args.package_dir.resolve()
    if not root.is_dir(): parser.error(f'not a directory: {root}')
    updates = []
    try:
        for name, patcher in PATCHERS.items():
            p = locate(root, name)
            old = p.read_text(encoding='utf-8')
            new = patcher(old)
            if name.endswith('.py'): compile(new, name, 'exec')
            updates.append((p, old, new))
    except (ValueError, OSError, SyntaxError) as exc:
        parser.exit(1, f'No files changed: {exc}\n')
    for p, old, new in updates:
        print(''.join(difflib.unified_diff(old.splitlines(True), new.splitlines(True),
              fromfile=str(p.relative_to(root)), tofile=str(p.relative_to(root)) + ' (modified)')), end='')
    if not args.apply:
        print('\nDry run only. Add --apply to modify the five files.')
        return
    backup = root / ('.localization_backup_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    try:
        for p, old, new in updates:
            dest = backup / p.relative_to(root)
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(p, dest)
        for p, old, new in updates:
            p.write_text(new, encoding='utf-8')
    except OSError:
        for p, _, _ in updates:
            src = backup / p.relative_to(root)
            if src.is_file(): shutil.copy2(src, p)
        raise
    print(f'\nUpdated five files. Backups: {backup}')

if __name__ == '__main__':
    main()
