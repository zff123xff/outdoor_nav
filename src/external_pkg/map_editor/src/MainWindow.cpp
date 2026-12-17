/**
******************************************************************************
*
* @file       MainWindow.cpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      主窗口实现：布局、地图配置、视图定位、栅格文件操作与操作日志。
*
*****************************************************************************/

#include "MainWindow.hpp"
#include "MapEditorView.hpp"
#include "ros_map_bridge.hpp"
#include "navigation_goal_message.hpp"

#include <QAbstractButton>
#include <QAction>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QDateTime>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QSettings>
#include <QDir>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QKeySequence>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QVariant>
#include <algorithm>
#include <QTemporaryFile>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScopedValueRollback>
#include <QScrollBar>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSlider>
#include <QSplitter>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTimer>
#include <QUuid>
#include <QToolBar>
#include <QThread>
#include <QVBoxLayout>
#include <QWidget>
#include <QStatusBar>
#include <QByteArray>
#include <QImage>

#include <cerrno>
#include <cmath>
#include <csignal>
#include <sys/types.h>
#include <unistd.h>

// ---- 常量 ----------------------------------------------------------------
static constexpr int kToolSelect   = 0;
static constexpr int kToolMeasure  = 5;
static constexpr int kToolInitialPose = 10;
static constexpr int kToolNavigationGoal = 11;
static constexpr int kToolRasterPaint   = 6;
static constexpr int kToolRasterErase   = 7;
static constexpr int kToolRasterUnscan  = 8;
static constexpr int kToolRasterMask    = 9;

namespace {

QString shellQuote(const QString &value)
{
    QString quoted = value;
    quoted.replace(QLatin1Char('\''), QStringLiteral("'\\''"));
    return QStringLiteral("'") + quoted + QStringLiteral("'");
}

bool matchesLogSource(const QString &source, const QStringList &nodes)
{
    for (const QString &node : nodes)
        if (source == node || source.startsWith(node + QLatin1Char('.')))
            return true;
    return false;
}

bool processGroupExists(qint64 processGroupId)
{
    if (processGroupId <= 0)
        return false;
    if (::kill(-static_cast<pid_t>(processGroupId), 0) == 0)
        return true;
    return errno == EPERM;
}

void startInProcessGroup(QProcess *process, const QString &program, const QStringList &arguments)
{
    QStringList isolatedArguments{program};
    isolatedArguments.append(arguments);
    process->start(QStringLiteral("/usr/bin/setsid"), isolatedArguments);
}

void stopProcessGroup(QProcess *process, qint64 &processGroupId, int gracePeriodMs)
{
    if (!process)
        return;

    if (process->state() == QProcess::Starting)
        process->waitForStarted(1000);
    if (processGroupId <= 0 && process->state() != QProcess::NotRunning)
        processGroupId = process->processId();

    if (processGroupId <= 0) {
        processGroupId = 0;
        return;
    }

    const auto pgid = static_cast<pid_t>(processGroupId);
    if (!processGroupExists(processGroupId)) {
        if (process->state() != QProcess::NotRunning) {
            process->terminate();
            if (!process->waitForFinished(gracePeriodMs)) {
                process->kill();
                process->waitForFinished(1000);
            }
        }
        processGroupId = 0;
        return;
    }

    ::kill(-pgid, SIGTERM);
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < gracePeriodMs && processGroupExists(processGroupId)) {
        if (process->state() != QProcess::NotRunning)
            process->waitForFinished(50);
        if (processGroupExists(processGroupId))
            QThread::msleep(25);
    }

    if (processGroupExists(processGroupId))
        ::kill(-pgid, SIGKILL);
    if (process->state() != QProcess::NotRunning && !process->waitForFinished(1000)) {
        process->kill();
        process->waitForFinished(1000);
    }
    processGroupId = 0;
}

}  // namespace

static bool isRasterToolId(int id)
{
    return id >= kToolRasterPaint && id <= kToolRasterMask;
}

// ========================================================================

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    setWindowTitle(tr("地图编辑器"));
    resize(1600, 900);

    view_ = new MapEditorView;
    mappingView_ = new MapEditorView;
    mappingView_->setTool(MapEditorView::Tool::Select);
    rosBridge_ = new RosMapBridge(this);
    connect(rosBridge_, &RosMapBridge::occupancyMapReceived, this,
            [this](const QImage &image, double resolution, double x, double y, double yaw, const QString &frame) {
        if (!remoteMode()) onLiveMap(image, resolution, x, y, yaw, frame);
    });
    connect(rosBridge_, &RosMapBridge::staticMapReceived, this,
            [this](const QImage &image, double resolution, double x, double y, double yaw, const QString &frame) {
        if (!remoteMode()) onStaticMap(image, resolution, x, y, yaw, frame);
    });
    connect(rosBridge_, &RosMapBridge::robotPoseReceived, this,
            [this](double x, double y, double yaw, const QString &frame) {
        if (!remoteMode()) onLivePose(x, y, yaw, frame);
    });
    connect(rosBridge_, &RosMapBridge::localizationPoseReceived, this,
            [this](double x, double y, double yaw, const QString &frame) {
        if (!remoteMode()) onLocalizationPose(x, y, yaw, frame);
    });
    connect(rosBridge_, &RosMapBridge::globalCostmapReceived, this,
            [this](int width, int height, double resolution, double x, double y, double yaw,
                   const QByteArray &data, const QString &frame) {
        if (!remoteMode()) onGlobalCostmap(width, height, resolution, x, y, yaw, data, frame);
    });
    connect(rosBridge_, &RosMapBridge::rosLogReceived, this,
            [this](const QString &node, int level, const QString &message) {
        if (!remoteMode()) appendLog(node, level, message);
    });
    connect(rosBridge_, &RosMapBridge::backendStatusReceived, this,
            [this](const QString &status, int publishers, bool initialPoseReady, bool amclReady, bool event) {
        if (!remoteMode()) onBackendStatus(status, publishers, initialPoseReady, amclReady, event);
    });
    rosBridge_->start();
    statusBar()->showMessage(tr("等待 ROS 地图 slam/occupancy_grid 或 map，以及位姿 slam/map_pose"));

    // ---- YAML 预览 ----
    auto *yamlGroup = new QGroupBox(tr("栅格 YAML"));
    auto *yamlLay = new QVBoxLayout(yamlGroup);
    yamlPreview_ = new QPlainTextEdit;
    yamlPreview_->setReadOnly(true);
    yamlPreview_->setMaximumBlockCount(100);
    yamlPreview_->setMinimumHeight(100);
    yamlPreview_->setPlaceholderText(tr("加载栅格地图后显示 YAML 内容"));
    yamlPreview_->setStyleSheet(
        QStringLiteral("QPlainTextEdit { background-color: #ffffff; border: 1px solid #c8c8c8; border-radius: 3px; font-size: 11px; }"));
    yamlLay->addWidget(yamlPreview_);

    // ---- 说明 ----
    helpGroup_ = new QGroupBox(tr("说明"));
    auto *helpLay = new QVBoxLayout(helpGroup_);
    helpLay->setContentsMargins(8, 8, 8, 8);
    legendLabel_ = new QLabel;
    legendLabel_->setWordWrap(true);
    legendLabel_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    auto *helpScroll = new QScrollArea;
    helpScroll->setWidgetResizable(true);
    helpScroll->setFrameShape(QFrame::NoFrame);
    helpScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    helpScroll->setMinimumHeight(100);
    helpScroll->setWidget(legendLabel_);
    helpLay->addWidget(helpScroll);

    // ---- 操作日志 ----
    auto *logSection = new QWidget;
    auto *logSectionLay = new QVBoxLayout(logSection);
    logSectionLay->setContentsMargins(0, 0, 0, 0);
    logSectionLay->setSpacing(4);
    auto *logTitle = new QLabel(tr("ROS / 操作日志"));
    logTitle->setStyleSheet(QStringLiteral("font-weight: 600;"));
    auto *logHeader = new QHBoxLayout;
    auto *clearLogButton = new QPushButton(tr("清空日志"));
    clearLogButton->setToolTip(tr("清除当前操作日志显示"));
    logHeader->addWidget(logTitle);
    logHeader->addStretch();
    logHeader->addWidget(clearLogButton);
    connect(clearLogButton, &QPushButton::clicked, this, [this] {
        logEntries_.clear();
        if (opLogEdit_)
            opLogEdit_->clear();
    });
    auto *logFilters = new QHBoxLayout;
    logNodeCombo_ = new QComboBox;
    logNodeCombo_->addItem(tr("全部节点"), QString());
    logNodeCombo_->setMinimumWidth(150);
    logNodeCombo_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    logLevelCombo_ = new QComboBox;
    logLevelCombo_->addItem(tr("全部级别"), 0);
    logLevelCombo_->addItem(QStringLiteral("DEBUG"), 10);
    logLevelCombo_->addItem(QStringLiteral("INFO"), 20);
    logLevelCombo_->addItem(QStringLiteral("WARN"), 30);
    logLevelCombo_->addItem(QStringLiteral("ERROR"), 40);
    logFilters->addWidget(logNodeCombo_, 1);
    logFilters->addWidget(logLevelCombo_);
    connect(logNodeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this] { refreshLogDisplay(); });
    connect(logLevelCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this] { refreshLogDisplay(); });
    opLogEdit_ = new QPlainTextEdit;
    opLogEdit_->setReadOnly(true);
    opLogEdit_->setMaximumBlockCount(3000);
    opLogEdit_->setMinimumHeight(250);
    opLogEdit_->setPlaceholderText(tr("ROS 节点、导航进程及任务反馈日志显示在此处"));
    opLogEdit_->setStyleSheet(
        QStringLiteral("QPlainTextEdit { background-color: #ffffff; border: 1px solid #c8c8c8; border-radius: 3px; }"));
    // Application DEBUG control is separate from the display filter.
    auto *debugControls = new QHBoxLayout;
    auto *debugTarget = new QComboBox;
    debugTarget->addItem(QStringLiteral("FAST-LIO"), QStringLiteral("fast_lio"));
    debugTarget->addItem(QStringLiteral("lio_backend"), QStringLiteral("lio_backend"));
    auto *debugMode = new QComboBox;
    debugMode->addItem(tr("关闭 DEBUG"), false);
    debugMode->addItem(tr("开启 DEBUG"), true);
    auto *applyDebug = new QPushButton(tr("应用"));
    applyDebug->setToolTip(tr("控制节点的项目 DEBUG 日志，不改变显示筛选或定位状态"));
    debugControls->addWidget(debugTarget, 1);
    debugControls->addWidget(debugMode, 1);
    debugControls->addWidget(applyDebug);
    connect(applyDebug, &QPushButton::clicked, this, [this, debugTarget, debugMode, applyDebug] {
        if (!requireRemoteConnection()) return;
        QString ns = namespaceEdit_->text().trimmed();
        while (ns.startsWith(QLatin1Char('/'))) ns.remove(0, 1);
        while (ns.endsWith(QLatin1Char('/'))) ns.chop(1);
        static const QRegularExpression validNs(QStringLiteral(R"(^[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*$)"));
        if (!validNs.match(ns).hasMatch()) {
            appendOperationLog(tr("DEBUG 控制失败：机器人命名空间无效"));
            return;
        }
        const QString target = QStringLiteral("/") + ns + QStringLiteral("/") + debugTarget->currentData().toString();
        const bool enabled = debugMode->currentData().toBool();
        const QString mode = enabled ? tr("DEBUG 开启") : tr("DEBUG 关闭");
        const QStringList args{QStringLiteral("service"), QStringLiteral("call"),
            target + QStringLiteral("/set_debug_stream"), QStringLiteral("std_srvs/srv/SetBool"),
            enabled ? QStringLiteral("{data: true}") : QStringLiteral("{data: false}")};
        auto *request = new QProcess(this);
        auto *timeout = new QTimer(request);
        timeout->setSingleShot(true);
        applyDebug->setEnabled(false);
        debugTarget->setEnabled(false);
        debugMode->setEnabled(false);
        auto finish = [this, request, timeout, applyDebug, debugTarget, debugMode, target, mode](bool success, const QString &detail) {
            if (request->property("debugFinished").toBool()) return;
            request->setProperty("debugFinished", true);
            timeout->stop();
            applyDebug->setEnabled(true);
            debugTarget->setEnabled(true);
            debugMode->setEnabled(true);
            if (success) appendOperationLog(tr("%1 项目日志已切换至 %2").arg(target, mode));
            else appendOperationLog(tr("%1 日志控制未确认：%2").arg(target, detail.left(600)));
            request->deleteLater();
        };
        connect(request, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
            [request, finish](int code, QProcess::ExitStatus status) {
                const QString output = QString::fromUtf8(request->readAllStandardOutput());
                const QString error = QString::fromUtf8(request->readAllStandardError());
                static const QRegularExpression accepted(QStringLiteral(R"(\bsuccess\s*[:=]\s*true\b)"), QRegularExpression::CaseInsensitiveOption);
                const bool success = status == QProcess::NormalExit && code == 0 && accepted.match(output).hasMatch();
                finish(success, (output + QLatin1Char(' ') + error).trimmed());
            });
        connect(request, &QProcess::errorOccurred, this, [request, finish](QProcess::ProcessError error) {
            if (error == QProcess::FailedToStart) finish(false, request->errorString());
        });
        connect(timeout, &QTimer::timeout, this, [request, finish] {
            // Prevent a late finished signal from reporting a misleading success.
            finish(false, tr("服务调用超时；节点是否已应用请求未知"));
            if (request->state() != QProcess::NotRunning) request->kill();
        });
        appendOperationLog(tr("请求 %1 项目日志切换至 %2").arg(target, mode));
        timeout->start(10000);
        if (remoteMode())
            request->start(QStringLiteral("ssh"), sshArguments(remoteRosCommand(args)));
        else
            request->start(QStringLiteral("ros2"), args);
    });
    logSectionLay->addLayout(logHeader);
    logSectionLay->addLayout(debugControls);
    logSectionLay->addLayout(logFilters);
    logSectionLay->addWidget(opLogEdit_, 1);

    // ---- 右侧面板 ----
    auto *right = new QWidget;
    right->setMinimumWidth(320);
    auto *rightLay = new QVBoxLayout(right);
    rightLay->setContentsMargins(0, 0, 0, 0);
    auto *rightContent = new QWidget;
    auto *rightContentLay = new QVBoxLayout(rightContent);
    auto *operatorGroup = new QGroupBox(rosBridge_->simulationMode() ? tr("仿真任务") : tr("真机任务"));
    auto *operatorLayout = new QVBoxLayout(operatorGroup);
    auto *namespaceForm = new QFormLayout;
    namespaceEdit_ = new QLineEdit(rosBridge_->robotNamespace());
    namespaceEdit_->setReadOnly(true);
    namespaceForm->addRow(tr("机器人命名空间"), namespaceEdit_);
    operatorLayout->addLayout(namespaceForm);
    auto *connectionGroup = new QGroupBox(tr("连接方式"));
    auto *connectionForm = new QFormLayout(connectionGroup);
    connectionMode_ = new QComboBox;
    connectionMode_->addItem(tr("本机 ROS"));
    connectionMode_->addItem(tr("SSH 远端"));
    sshHostEdit_ = new QLineEdit;
    sshHostEdit_->setPlaceholderText(tr("主机名或 IP"));
    sshUserEdit_ = new QLineEdit;
    sshUserEdit_->setPlaceholderText(tr("SSH 用户"));
    sshPortEdit_ = new QLineEdit(QStringLiteral("22"));
    remoteDomainEdit_ = new QLineEdit;
    remoteDomainEdit_->setPlaceholderText(tr("留空使用远端环境"));
    remoteProjectEdit_ = new QLineEdit;
    remoteProjectEdit_->setPlaceholderText(tr("远端 outdoor_nav_1111 项目绝对路径"));
    auto *connectButton = new QPushButton(tr("连接 / 验证"));
    remoteStatus_ = new QLabel(tr("未连接"));
    connectionForm->addRow(tr("模式"), connectionMode_);
    connectionForm->addRow(tr("主机"), sshHostEdit_);
    connectionForm->addRow(tr("用户"), sshUserEdit_);
    connectionForm->addRow(tr("端口"), sshPortEdit_);
    connectionForm->addRow(tr("远端 ROS_DOMAIN_ID"), remoteDomainEdit_);
    connectionForm->addRow(tr("远端项目路径"), remoteProjectEdit_);
    connectionForm->addRow(connectButton, remoteStatus_);
    operatorLayout->addWidget(connectionGroup);
    QSettings settings(QStringLiteral("outdoor_nav"), QStringLiteral("map_editor"));
    sshHostEdit_->setText(settings.value(QStringLiteral("ssh/host")).toString());
    sshUserEdit_->setText(settings.value(QStringLiteral("ssh/user")).toString());
    sshPortEdit_->setText(settings.value(QStringLiteral("ssh/port"), QStringLiteral("22")).toString());
    remoteDomainEdit_->setText(settings.value(QStringLiteral("ssh/domain")).toString());
    remoteProjectEdit_->setText(settings.value(QStringLiteral("ssh/project")).toString());
    connectionMode_->setCurrentIndex(settings.value(QStringLiteral("ssh/mode"), 0).toInt());
    connect(connectButton, &QPushButton::clicked, this, &MainWindow::connectRemote);
    connect(connectionMode_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
        resetBackendStatus();
        localizationPoseTimeMs_ = 0;
        localizationFrame_.clear();
        liveMapReceiptTimeMs_ = 0;
        globalCostmap_ = CostmapSnapshot{};
        if (index == 1 && mapDirectoryEdit_ && mapDirectoryEdit_->text().trimmed().isEmpty())
            mapDirectoryEdit_->setText(QStringLiteral("."));
        if (index == 0 && remoteTelemetry_) {
            qint64 groupId = remoteTelemetry_->processId();
            stopProcessGroup(remoteTelemetry_, groupId, 1000);
            remoteConnected_ = false;
            remoteStatus_->setText(tr("未连接"));
        }
    });
    for (auto *edit : {sshHostEdit_, sshUserEdit_, sshPortEdit_, remoteProjectEdit_, remoteDomainEdit_})
        connect(edit, &QLineEdit::textChanged, this, [this] {
            remoteConnected_ = false;
            resetBackendStatus();
            localizationPoseTimeMs_ = 0;
            localizationFrame_.clear();
            liveMapReceiptTimeMs_ = 0;
            globalCostmap_ = CostmapSnapshot{};
            remoteStatus_->setText(tr("配置已修改，请重新连接"));
        });
    modeTabs_ = new QTabWidget;
    auto makeSpin = [](double minimum, double maximum, double value) {
        auto *spin = new QDoubleSpinBox;
        spin->setRange(minimum, maximum);
        spin->setDecimals(3);
        spin->setValue(value);
        return spin;
    };
    auto *gpsPage = new QWidget;
    auto *gpsForm = new QFormLayout(gpsPage);
    gpsX_ = makeSpin(-100000, 100000, 0);
    gpsY_ = makeSpin(-100000, 100000, 0);
    gpsForm->addRow(tr("目标 X / m"), gpsX_);
    gpsForm->addRow(tr("目标 Y / m"), gpsY_);
    gpsLat_ = makeSpin(-90, 90, 0);
    gpsLon_ = makeSpin(-180, 180, 0);
    gpsAlt_ = makeSpin(-1000, 10000, 0);
    gpsLat_->setDecimals(8);
    gpsLon_->setDecimals(8);
    gpsForm->addRow(tr("纬度 / °"), gpsLat_);
    gpsForm->addRow(tr("经度 / °"), gpsLon_);
    gpsForm->addRow(tr("海拔 / m"), gpsAlt_);
    auto *gpsGoalButton = new QPushButton(tr("发送经纬度目标"));
    gpsForm->addRow(gpsGoalButton);
    connect(gpsGoalButton, &QPushButton::clicked, this, [this] {
        onGpsGoalRequested(gpsLat_->value(), gpsLon_->value(), gpsAlt_->value());
    });
    modeTabs_->addTab(gpsPage, tr("GPS 导航"));

    auto *mappingPage = new QWidget;
    auto *mappingForm = new QFormLayout(mappingPage);
    mappingX_ = makeSpin(-100000, 100000, 0);
    mappingY_ = makeSpin(-100000, 100000, 0);
    mappingLength_ = makeSpin(0.1, 10000, 10);
    mappingWidth_ = makeSpin(0.1, 10000, 8);
    mapOutputEdit_ = new QLineEdit;
    mapOutputEdit_->setPlaceholderText(tr("地图输出目录（必填）"));
    mappingAreaSearchCheck_ = new QCheckBox(tr("启用区域搜索（区域仅约束搜索任务，不限制建图画布）"));
    mappingAreaSearchCheck_->setChecked(true);
    mappingForm->addRow(mappingAreaSearchCheck_);
    oldPcdEdit_ = new QLineEdit;
    oldPcdEdit_->setPlaceholderText(tr("旧 PCD 路径（可选）"));
    mappingForm->addRow(tr("中心 X / m"), mappingX_);
    mappingForm->addRow(tr("中心 Y / m"), mappingY_);
    mappingForm->addRow(tr("长度 / m"), mappingLength_);
    mappingForm->addRow(tr("宽度 / m"), mappingWidth_);
    mappingForm->addRow(tr("输出目录"), mapOutputEdit_);
    mappingForm->addRow(tr("旧 PCD"), oldPcdEdit_);
    auto *saveMappingButton = new QPushButton(tr("保存建图成果"));
    mappingForm->addRow(saveMappingButton);
    connect(saveMappingButton, &QPushButton::clicked, this, &MainWindow::saveMappingResults);
    modeTabs_->addTab(mappingPage, tr("雷达建图"));

    auto *networkPage = new QWidget;
    auto *networkForm = new QFormLayout(networkPage);
    mapDirectoryEdit_ = new QLineEdit;
    mapDirectoryEdit_->setPlaceholderText(tr("本机模式填写绝对路径；SSH 模式填写远端项目内相对路径"));
    if (remoteMode())
        mapDirectoryEdit_->setText(QStringLiteral("."));
    auto *directoryRow = new QWidget;
    auto *directoryRowLayout = new QHBoxLayout(directoryRow);
    directoryRowLayout->setContentsMargins(0, 0, 0, 0);
    directoryRowLayout->addWidget(mapDirectoryEdit_);
    auto *browseDirectory = new QPushButton(tr("浏览…"));
    directoryRowLayout->addWidget(browseDirectory);
    connect(browseDirectory, &QPushButton::clicked, this, [this] {
        if (remoteMode()) {
            if (!requireRemoteConnection())
                return;
            browseRemoteMapDirectory();
            return;
        }
        const QString directory = QFileDialog::getExistingDirectory(
            this, tr("选择地图目录"), mapDirectoryEdit_->text().trimmed());
        if (!directory.isEmpty())
            selectMapDirectory(directory);
    });
    pcdPathEdit_ = new QLineEdit;
    pcdPathEdit_->setPlaceholderText(tr("本机为绝对路径；SSH 模式为遠端項目內相對路徑"));
    auto makeMapFileRow = [this](QLineEdit *edit, const QString &caption,
                                 const QString &filters, const QStringList &patterns) {
        auto *row = new QWidget;
        auto *layout = new QHBoxLayout(row);
        layout->setContentsMargins(0, 0, 0, 0);
        layout->addWidget(edit);
        auto *browse = new QPushButton(tr("選擇…"));
        layout->addWidget(browse);
        connect(browse, &QPushButton::clicked, this, [this, edit, caption, filters, patterns] {
            if (!remoteMode()) {
                const QString path = QFileDialog::getOpenFileName(
                    this, caption, edit->text().trimmed(), filters);
                if (!path.isEmpty()) {
                    edit->setText(path);
                    if (edit == pcdPathEdit_)
                        loadSelectedPcdPreview();
                }
                return;
            }
            if (!requireRemoteConnection())
                return;
            QString relativeDirectory = mapDirectoryEdit_->text().trimmed();
            if (relativeDirectory.isEmpty())
                relativeDirectory = QStringLiteral(".");
            const QString remoteDirectory = navigationPath(relativeDirectory);
            if (remoteDirectory.isEmpty())
                return;
            QString patternExpression;
            for (const QString &pattern : patterns) {
                if (!patternExpression.isEmpty())
                    patternExpression += QStringLiteral(" -o ");
                patternExpression += QStringLiteral("-name %1").arg(shellQuote(pattern));
            }
            const QString command = QStringLiteral("find %1 -maxdepth 1 -type f \\( %2 \\) -printf '%f\\n' | sort")
                .arg(shellQuote(remoteDirectory), patternExpression);
            QProcess process;
            process.start(QStringLiteral("ssh"), sshArguments(command));
            if (!process.waitForStarted(2500)) {
                appendOperationLog(tr("讀取遠端地圖文件失敗：%1").arg(process.errorString()));
                return;
            }
            if (!process.waitForFinished(12000)) {
                process.kill();
                process.waitForFinished(1000);
                appendOperationLog(tr("讀取遠端地圖文件逾時"));
                return;
            }
            if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0) {
                appendOperationLog(tr("讀取遠端地圖文件失敗：%1")
                    .arg(QString::fromUtf8(process.readAllStandardError()).trimmed()));
                return;
            }
            QStringList files = QString::fromUtf8(process.readAllStandardOutput())
                .split(QLatin1Char('\n'), Qt::SkipEmptyParts);
            if (files.isEmpty()) {
                appendOperationLog(tr("所選遠端目錄中沒有符合類型的地圖文件"));
                return;
            }
            bool accepted = false;
            const QString selected = QInputDialog::getItem(this, caption,
                tr("遠端項目內文件"), files, files.indexOf(QFileInfo(edit->text()).fileName()),
                false, &accepted);
            if (accepted) {
                edit->setText(QDir(relativeDirectory).filePath(selected));
                if (edit == pcdPathEdit_)
                    loadSelectedPcdPreview();
            }
        });
        return row;
    };
    auto *pcdRow = makeMapFileRow(pcdPathEdit_, tr("選擇 PCD 地圖"),
        tr("PCD 地图 (*.pcd)"), {QStringLiteral("*.pcd")});
    mapSourceCombo_ = new QComboBox;
    mapSourceCombo_->addItems({QStringLiteral("auto"), QStringLiteral("pcd"), QStringLiteral("grid")});
    tomogramPathEdit_ = new QLineEdit;
    tomogramPathEdit_->setPlaceholderText(tr("可選；SSH 模式填寫遠端項目內相對路徑"));
    auto *tomogramRow = makeMapFileRow(tomogramPathEdit_, tr("選擇層析地圖"),
        tr("Pickle 地图 (*.pickle)"), {QStringLiteral("*.pickle")});
    networkX_ = makeSpin(-100000, 100000, 0);
    networkY_ = makeSpin(-100000, 100000, 0);
    networkZ_ = makeSpin(-1000, 1000, 0);
    networkYaw_ = makeSpin(-360, 360, 0);
    networkYaw_->setSuffix(tr("°"));
    networkX_->setDecimals(8);
    networkY_->setDecimals(8);
    networkZ_->setDecimals(8);
    networkYaw_->setDecimals(8);
    networkForm->addRow(tr("地图目录"), directoryRow);
    networkForm->addRow(tr("PCD 地图"), pcdRow);
    networkForm->addRow(tr("层析地图"), tomogramRow);
    networkForm->addRow(tr("地图来源"), mapSourceCombo_);
    networkForm->addRow(tr("目标 X / m"), networkX_);
    networkForm->addRow(tr("目标 Y / m"), networkY_);
    networkForm->addRow(tr("目标 Z / m"), networkZ_);
    networkForm->addRow(tr("目标 yaw / °"), networkYaw_);
    auto *goalTools = new QHBoxLayout;
    auto *reselectGoal = new QPushButton(tr("重新选取"));
    auto *cancelGoal = new QPushButton(tr("取消选点"));
    auto *sendGoal = new QPushButton(tr("确认发送"));
    goalTools->addWidget(reselectGoal);
    goalTools->addWidget(cancelGoal);
    goalTools->addWidget(sendGoal);
    networkForm->addRow(goalTools);
    navigationGoalStatus_ = new QLabel(tr("未选取导航目标"));
    navigationGoalStatus_->setWordWrap(true);
    networkForm->addRow(tr("目标状态"), navigationGoalStatus_);
    connect(reselectGoal, &QPushButton::clicked, this, &MainWindow::selectNavigationGoalTool);
    connect(cancelGoal, &QPushButton::clicked, this, &MainWindow::cancelNavigationGoalSelection);
    connect(sendGoal, &QPushButton::clicked, this, &MainWindow::sendNavigationGoal);
    auto refreshSelectedNavigationGoal = [this](double) {
        if (!navigationGoalSelected_)
            return;
        const double yaw = networkYaw_->value() * 3.14159265358979323846 / 180.0;
        view_->setNavigationGoalMarker(networkX_->value(), networkY_->value(), yaw);
        navigationGoalStatus_->setText(tr("已选目标：x=%1, y=%2, z=%3 m，yaw=%4°（%5）")
            .arg(networkX_->value(), 0, 'f', 3).arg(networkY_->value(), 0, 'f', 3)
            .arg(networkZ_->value(), 0, 'f', 3).arg(networkYaw_->value(), 0, 'f', 2)
            .arg(currentMapFrame()));
    };
    connect(networkX_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, refreshSelectedNavigationGoal);
    connect(networkY_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, refreshSelectedNavigationGoal);
    connect(networkZ_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, refreshSelectedNavigationGoal);
    connect(networkYaw_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, refreshSelectedNavigationGoal);
    modeTabs_->addTab(networkPage, tr("室内地图导航"));
    operatorLayout->addWidget(modeTabs_);
    auto *initialPoseGroup = new QGroupBox(tr("地图初始位姿"));
    auto *initialPoseForm = new QFormLayout(initialPoseGroup);
    initialX_ = makeSpin(-100000, 100000, 0);
    initialY_ = makeSpin(-100000, 100000, 0);
    initialZ_ = makeSpin(-1000, 1000, 0);
    initialPoseForm->addRow(tr("初始 X / m"), initialX_);
    initialPoseForm->addRow(tr("初始 Y / m"), initialY_);
    initialPoseForm->addRow(tr("初始 Z / m"), initialZ_);
    backendStatusLabel_ = new QLabel(tr("等待后端状态"));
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
    localizationStatusTimer->start(250);
    connect(view_, &MapEditorView::initialPoseSelected, this, [this](double x, double y, double yaw) {
        initialPoseSelected_ = true;
        initialYawRadians_ = yaw;
        initialX_->setValue(x);
        initialY_->setValue(y);
        view_->setInitialPoseMarker(x, y, yaw);
        refreshLocalizationStatus();
        appendOperationLog(tr("已选择初始位姿 (%1, %2) m，朝向 %3°；设置高度后发送")
            .arg(x, 0, 'f', 3).arg(y, 0, 'f', 3)
            .arg(yaw * 180.0 / 3.141592653589793, 0, 'f', 1));
    });
    connect(view_, &MapEditorView::initialPoseCleared, this, [this] {
        initialPoseSelected_ = false;
        refreshLocalizationStatus();
    });
    auto updateInitialMarker = [this](double) {
        if (initialPoseSelected_)
            view_->setInitialPoseMarker(initialX_->value(), initialY_->value(), initialYawRadians_);
    };
    connect(initialX_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, updateInitialMarker);
    connect(initialY_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, updateInitialMarker);
    connect(sendInitialPoseButton_, &QPushButton::clicked, this, [this] {
        if (!initialPoseAllowed()) {
            appendOperationLog(tr("定位请求未发送：后端状态或通信条件不允许"));
            refreshLocalizationStatus();
            return;
        }
        if (!initialPoseSelected_) {
            appendOperationLog(tr("请先在地图上拖出初始位姿箭头"));
            return;
        }
        const double x = initialX_->value(), y = initialY_->value(), z = initialZ_->value();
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
    });
    operatorLayout->addWidget(initialPoseGroup);
    auto *modeButtons = new QHBoxLayout;
    auto *startButton = new QPushButton(tr("启动导航"));
    auto *taskButton = new QPushButton(tr("下发任务"));
    auto *stopButton = new QPushButton(tr("停止导航"));
    modeButtons->addWidget(startButton);
    modeButtons->addWidget(taskButton);
    modeButtons->addWidget(stopButton);
    operatorLayout->addLayout(modeButtons);
    connect(startButton, &QPushButton::clicked, this, &MainWindow::startMode);
    connect(taskButton, &QPushButton::clicked, this, &MainWindow::submitTask);
    connect(stopButton, &QPushButton::clicked, this, &MainWindow::stopMode);
    rightContentLay->addWidget(operatorGroup);
    rightContentLay->addWidget(yamlGroup);
    rightContentLay->addWidget(helpGroup_);
    rightContentLay->addStretch();
    auto *rightScroll = new QScrollArea;
    rightScroll->setWidgetResizable(true);
    rightScroll->setFrameShape(QFrame::NoFrame);
    rightScroll->setWidget(rightContent);
    rightLay->addWidget(rightScroll);
    logSection->setMinimumWidth(360);

    QObject::connect(view_, &MapEditorView::operationLogged, this, &MainWindow::appendOperationLog);
    QObject::connect(view_, &MapEditorView::rasterStateChanged, this, &MainWindow::onRasterStateChanged);
    connect(view_, &MapEditorView::navigationGoalSelected,
            this, &MainWindow::onNavigationGoalSelected);
    connect(view_, &MapEditorView::navigationGoalSelectionCanceled, this, [this] {
        if (leftToolGrp_ && leftToolGrp_->button(kToolSelect))
            leftToolGrp_->button(kToolSelect)->click();
        if (navigationGoalStatus_)
            navigationGoalStatus_->setText(navigationGoalSelected_
                ? tr("已退出选点模式；目标仍保留") : tr("已退出目标选取模式"));
    });
    auto *escapeGoalShortcut = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    escapeGoalShortcut->setContext(Qt::WindowShortcut);
    connect(escapeGoalShortcut, &QShortcut::activated, this, [this] {
        if (view_ && view_->tool() == MapEditorView::Tool::NavigationGoal) {
            view_->setTool(MapEditorView::Tool::Select);
            if (leftToolGrp_ && leftToolGrp_->button(kToolSelect))
                leftToolGrp_->button(kToolSelect)->click();
            navigationGoalStatus_->setText(navigationGoalSelected_
                ? tr("已退出选点模式；目标仍保留") : tr("已退出目标选取模式"));
        }
    });

    // ---- 独立建图与导航画布 ----
    canvasTabs_ = new QTabWidget;
    canvasTabs_->addTab(mappingView_, tr("建图画布"));
    canvasTabs_->addTab(view_, tr("雷达导航画布"));
    canvasTabs_->setCurrentIndex(1);

    // ---- 画布、任务和日志并列 ----
    auto *centerSplit = new QSplitter(Qt::Horizontal, this);
    centerSplit->addWidget(canvasTabs_);
    centerSplit->addWidget(right);
    centerSplit->addWidget(logSection);
    centerSplit->setChildrenCollapsible(false);
    centerSplit->setStretchFactor(0, 1);
    centerSplit->setStretchFactor(1, 0);
    centerSplit->setStretchFactor(2, 0);
    centerSplit->setSizes({760, 360, 440});

    connect(modeTabs_, &QTabWidget::currentChanged, this, [this](int index) {
        if (canvasTabs_)
            canvasTabs_->setCurrentIndex(index == 1 ? 0 : 1);
    });

    // ---- 左工具栏 ----
    auto *leftToolPanel = new QWidget;
    leftToolPanel->setFixedWidth(100);
    auto *leftToolLay = new QVBoxLayout(leftToolPanel);
    leftToolLay->setContentsMargins(6, 8, 6, 8);
    leftToolLay->setSpacing(6);
    leftToolGrp_ = new QButtonGroup(this);
    leftToolGrp_->setExclusive(true);
    auto addLeftToolBtn = [leftToolLay, this](const QString &text, int id) -> QPushButton * {
        auto *b = new QPushButton(text);
        b->setCheckable(true);
        b->setMinimumHeight(40);
        leftToolGrp_->addButton(b, id);
        leftToolLay->addWidget(b);
        return b;
    };
    addLeftToolBtn(tr("选择"), kToolSelect)->setChecked(true);
    addLeftToolBtn(tr("测距"), kToolMeasure);
    addLeftToolBtn(tr("选初始位置"), kToolInitialPose);
    addLeftToolBtn(tr("选取目标点"), kToolNavigationGoal);
    // 分隔
    auto *sep = new QFrame;
    sep->setFrameShape(QFrame::HLine);
    sep->setStyleSheet(QStringLiteral("QFrame { color: #aaa; }"));
    leftToolLay->addWidget(sep);
    addLeftToolBtn(tr("障碍区"), kToolRasterPaint);
    addLeftToolBtn(tr("橡皮"), kToolRasterErase);
    addLeftToolBtn(tr("未知区"), kToolRasterUnscan);
    addLeftToolBtn(tr("禁区"), kToolRasterMask);
    leftToolLay->addStretch();

    // ---- 主分割器 ----
    auto *mainSplit = new QSplitter(Qt::Horizontal, this);
    mainSplit->addWidget(leftToolPanel);
    mainSplit->addWidget(centerSplit);
    mainSplit->setStretchFactor(0, 0);
    mainSplit->setStretchFactor(1, 1);
    mainSplit->setSizes({100, 1500});

    setCentralWidget(mainSplit);

    // ---- 菜单栏 ----
    auto *mb = menuBar();

    QMenu *fileMenu = mb->addMenu(tr("文件"));
    fileMenu->addAction(tr("打开文件夹…"), this, &MainWindow::onOpenFolder);
    fileMenu->addSeparator();
    fileMenu->addAction(tr("打开栅格地图…"), this, &MainWindow::onOpenRasterMap);
    fileMenu->addAction(tr("打开 PCD 地图…"), this, &MainWindow::onOpenPcdMap);
    fileMenu->addAction(tr("保存栅格地图…"), this, &MainWindow::onSaveRasterMap);
    fileMenu->addAction(tr("保存禁区地图…"), this, &MainWindow::onSaveMask);

    QMenu *editMenu = mb->addMenu(tr("编辑"));
    actUndo_ = editMenu->addAction(tr("撤销"));
    actUndo_->setShortcut(QKeySequence::Undo);
    actRedo_ = editMenu->addAction(tr("重做"));
    actRedo_->setShortcut(QKeySequence::Redo);
    addAction(actUndo_);
    addAction(actRedo_);
    QObject::connect(actUndo_, &QAction::triggered, view_, &MapEditorView::undoRaster);
    QObject::connect(actRedo_, &QAction::triggered, view_, &MapEditorView::redoRaster);

    editMenu->addSeparator();
    actTranslate_ = editMenu->addAction(tr("平移…"));
    QObject::connect(actTranslate_, &QAction::triggered, this, [this]() {
        if (!view_)
            return;
        QDialog dlg(this);
        dlg.setWindowTitle(tr("平移地图"));
        auto *dxSpin = new QDoubleSpinBox(&dlg);
        dxSpin->setRange(-10000, 10000);
        dxSpin->setDecimals(3);
        dxSpin->setValue(0);
        auto *dySpin = new QDoubleSpinBox(&dlg);
        dySpin->setRange(-10000, 10000);
        dySpin->setDecimals(3);
        dySpin->setValue(0);
        auto *form = new QFormLayout;
        form->addRow(tr("Δx (米)"), dxSpin);
        form->addRow(tr("Δy (米)"), dySpin);
        auto *bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
        QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        auto *vl = new QVBoxLayout(&dlg);
        vl->addLayout(form);
        vl->addWidget(bb);
        if (dlg.exec() == QDialog::Accepted)
            view_->translateMapData(dxSpin->value(), dySpin->value());
    });

    actRotate_ = editMenu->addAction(tr("旋转…"));
    QObject::connect(actRotate_, &QAction::triggered, this, [this]() {
        if (!view_)
            return;
        // 默认旋转中心：有栅格时用地图中心，否则原点
        double defCx = 0, defCy = 0;
        if (view_->hasRasterMap()) {
            const RosMapYaml y = view_->rasterYaml();
            const double ox = y.origin.size() >= 1 ? y.origin[0] : 0;
            const double oy = y.origin.size() >= 2 ? y.origin[1] : 0;
            // 从 pgm 宽高推算... 但 view 没有直接暴露 pgm 尺寸
            // 用 scene bounds 反推大概范围
            defCx = ox;
            defCy = oy;
        }
        QDialog dlg(this);
        dlg.setWindowTitle(tr("旋转地图"));
        auto *cxSpin = new QDoubleSpinBox(&dlg);
        cxSpin->setRange(-1e6, 1e6);
        cxSpin->setDecimals(3);
        cxSpin->setValue(defCx);
        auto *cySpin = new QDoubleSpinBox(&dlg);
        cySpin->setRange(-1e6, 1e6);
        cySpin->setDecimals(3);
        cySpin->setValue(defCy);
        auto *angleSpin = new QDoubleSpinBox(&dlg);
        angleSpin->setRange(-180, 180);
        angleSpin->setDecimals(2);
        angleSpin->setSuffix(tr("°"));
        angleSpin->setValue(0);
        auto *form = new QFormLayout;
        form->addRow(tr("旋转中心 X (米)"), cxSpin);
        form->addRow(tr("旋转中心 Y (米)"), cySpin);
        form->addRow(tr("旋转角度"), angleSpin);
        auto *bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
        QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        auto *vl = new QVBoxLayout(&dlg);
        vl->addLayout(form);
        vl->addWidget(bb);
        if (dlg.exec() == QDialog::Accepted && std::abs(angleSpin->value()) > 0.001)
            view_->rotateMapData(cxSpin->value(), cySpin->value(), angleSpin->value());
    });

    // 图层菜单
    QMenu *layerMenu = mb->addMenu(tr("图层"));
    actShowRaster_ = layerMenu->addAction(tr("显示栅格地图"));
    actShowRaster_->setCheckable(true);
    actShowRaster_->setChecked(true);
    QObject::connect(actShowRaster_, &QAction::toggled, view_, &MapEditorView::setShowRaster);
    actShowMask_ = layerMenu->addAction(tr("显示禁区"));
    actShowMask_->setCheckable(true);
    actShowMask_->setChecked(true);
    QObject::connect(actShowMask_, &QAction::toggled, view_, &MapEditorView::setShowMask);
    actShowPcd_ = layerMenu->addAction(tr("显示 PCD 点云预览"));
    actShowPcd_->setCheckable(true);
    actShowPcd_->setChecked(true);
    QObject::connect(actShowPcd_, &QAction::toggled, view_, &MapEditorView::setShowPcd);

    // 占位菜单
    QMenu *winMenu = mb->addMenu(tr("窗口"));
    QAction *ph = winMenu->addAction(tr("（功能待添加）"));
    ph->setEnabled(false);

    QMenu *selMenu = mb->addMenu(tr("选择"));
    QAction *ph2 = selMenu->addAction(tr("（功能待添加）"));
    ph2->setEnabled(false);

    QMenu *moreMenu = mb->addMenu(tr("更多"));
    QAction *ph3 = moreMenu->addAction(tr("（功能待添加）"));
    ph3->setEnabled(false);

    // ---- 主工具栏 ----
    auto *tbMain = addToolBar(tr("主工具栏"));
    tbMain->setMovable(false);
    tbMain->addAction(actUndo_);
    tbMain->addAction(actRedo_);
    tbMain->addSeparator();

    // 工具栏堆栈：页面 0 = 缩放，页面 1 = 栅格形状+笔刷
    toolbarStack_ = new QStackedWidget;

    auto *zoomPage = new QWidget;
    auto *zoomLay = new QHBoxLayout(zoomPage);
    zoomLay->setContentsMargins(4, 2, 4, 2);
    zoomLay->setSpacing(6);
    auto *btnZoomOut = new QPushButton(tr("缩小"));
    auto *btnZoomIn = new QPushButton(tr("放大"));
    auto *btnZoomReset = new QPushButton(tr("重置缩放"));
    QObject::connect(btnZoomOut, &QPushButton::clicked, this, [this] {
        if (auto *canvas = qobject_cast<MapEditorView *>(canvasTabs_->currentWidget()))
            canvas->zoomOut();
    });
    QObject::connect(btnZoomIn, &QPushButton::clicked, this, [this] {
        if (auto *canvas = qobject_cast<MapEditorView *>(canvasTabs_->currentWidget()))
            canvas->zoomIn();
    });
    QObject::connect(btnZoomReset, &QPushButton::clicked, this, [this] {
        if (auto *canvas = qobject_cast<MapEditorView *>(canvasTabs_->currentWidget()))
            canvas->zoomReset();
    });
    zoomLay->addWidget(btnZoomOut);
    zoomLay->addWidget(btnZoomIn);
    zoomLay->addWidget(btnZoomReset);
    zoomLay->addStretch();

    auto *rasterPage = new QWidget;
    auto *rasterLay = new QHBoxLayout(rasterPage);
    rasterLay->setContentsMargins(4, 2, 4, 2);
    rasterLay->setSpacing(6);

    rasterShapeGrp_ = new QButtonGroup(this);
    rasterShapeGrp_->setExclusive(true);
    auto addShapeBtn = [rasterLay, this](const QString &text, int id) -> QPushButton* {
        auto *b = new QPushButton(text);
        b->setCheckable(true);
        b->setMinimumWidth(28);
        b->setStyleSheet(QStringLiteral("QPushButton { padding: 2px 4px; }"));
        rasterShapeGrp_->addButton(b, id);
        rasterLay->addWidget(b);
        return b;
    };
    addShapeBtn(tr("单点"), 0)->setChecked(true);
    addShapeBtn(tr("直线"), 1);
    addShapeBtn(tr("矩形"), 2);
    addShapeBtn(tr("多边形"), 3);

    QObject::connect(rasterShapeGrp_, &QButtonGroup::idClicked,
                     this, &MainWindow::updateRasterShape);

    // 填充复选框（橡皮时不显示，单点/直线时不显示）
    rasterFillCheck_ = new QCheckBox(tr("填充"));
    QObject::connect(rasterFillCheck_, &QCheckBox::toggled, view_, &MapEditorView::setRasterFill);
    rasterLay->addWidget(rasterFillCheck_);
    rasterFillCheck_->hide();

    brushLabel_ = new QLabel(tr("笔刷:2"));
    rasterLay->addWidget(brushLabel_);
    brushSlider_ = new QSlider(Qt::Horizontal);
    brushSlider_->setRange(1, 60);
    brushSlider_->setValue(2);
    brushSlider_->setFixedWidth(100);
    QObject::connect(brushSlider_, &QSlider::valueChanged, view_, [this](int v) {
        view_->setBrushRadius(v);
        brushLabel_->setText(tr("笔刷:%1").arg(v));
    });
    rasterLay->addWidget(brushSlider_);
    rasterLay->addStretch();

    toolbarStack_->addWidget(zoomPage);
    toolbarStack_->addWidget(rasterPage);
    toolbarStack_->setCurrentIndex(0);
    tbMain->addWidget(toolbarStack_);

    zoomPage->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);

    // ---- 连接 ----
    QObject::connect(leftToolGrp_, &QButtonGroup::idClicked, this,
                     &MainWindow::updateLeftTool);
    QObject::connect(view_, &MapEditorView::undoRedoAvailabilityChanged, this, &MainWindow::syncUndoRedoActions);


    updateLeftTool(leftToolGrp_->checkedId());
    syncUndoRedoActions();
    appendOperationLog(tr("就绪。可在下方查看操作记录。"));
}

void MainWindow::onLiveMap(const QImage &image, double resolution, double originX, double originY,
                           double originYaw, const QString &frame)
{
    mappingView_->setLiveOccupancyMap(image, resolution, originX, originY, originYaw);
    liveMapFrame_ = frame;
    liveOriginX_ = originX;
    liveOriginY_ = originY;
    liveMapReady_ = true;
    liveMapReceiptTimeMs_ = QDateTime::currentMSecsSinceEpoch();
    statusBar()->showMessage(tr("实时地图 %1 | 分辨率 %2 m/格 | 原点 (%3, %4)")
        .arg(frame).arg(resolution, 0, 'f', 3).arg(originX, 0, 'f', 2).arg(originY, 0, 'f', 2));
}

void MainWindow::onStaticMap(const QImage &image, double resolution, double originX, double originY,
                             double originYaw, const QString &frame)
{
    view_->setLiveOccupancyMap(image, resolution, originX, originY, originYaw);
    liveMapFrame_ = frame;
    liveOriginX_ = originX;
    liveOriginY_ = originY;
    liveMapReady_ = true;
    liveMapReceiptTimeMs_ = QDateTime::currentMSecsSinceEpoch();
    statusBar()->showMessage(tr("导航地图 %1 | 分辨率 %2 m/格 | 原点 (%3, %4)")
        .arg(frame).arg(resolution, 0, 'f', 3).arg(originX, 0, 'f', 2).arg(originY, 0, 'f', 2));
}

void MainWindow::onLivePose(double x, double y, double yaw, const QString &frame)
{
    view_->setLiveRobotPose(x, y, yaw);
    mappingView_->setLiveRobotPose(x, y, yaw);
    if (liveMapReady_) {
        statusBar()->showMessage(tr("地图 %1 原点 (%2, %3) | 机器人 %4: (%5, %6, %7°)")
            .arg(liveMapFrame_).arg(liveOriginX_, 0, 'f', 2).arg(liveOriginY_, 0, 'f', 2)
            .arg(frame).arg(x, 0, 'f', 2).arg(y, 0, 'f', 2).arg(yaw * 180.0 / 3.141592653589793, 0, 'f', 1));
    }
}

void MainWindow::onLocalizationPose(double, double, double, const QString &frame)
{
    localizationFrame_ = frame;
    localizationPoseTimeMs_ = QDateTime::currentMSecsSinceEpoch();
}

void MainWindow::onGlobalCostmap(int width, int height, double resolution, double originX, double originY,
                                 double originYaw, const QByteArray &data, const QString &frame)
{
    if (width <= 0 || height <= 0 || resolution <= 0.0 ||
        static_cast<qint64>(width) * height != data.size())
        return;
    globalCostmap_.width = width;
    globalCostmap_.height = height;
    globalCostmap_.resolution = resolution;
    globalCostmap_.originX = originX;
    globalCostmap_.originY = originY;
    globalCostmap_.originYaw = originYaw;
    globalCostmap_.data = data;
    globalCostmap_.frame = frame;
    globalCostmap_.receiptTimeMs = QDateTime::currentMSecsSinceEpoch();
}

bool MainWindow::initialPoseAllowed() const
{
    if (!initialPoseSelected_ || initialPoseRequestPending_ || initialPoseTransportPending_ ||
        (remoteMode() && !remoteConnected_) || !backendSnapshotClock_.isValid() ||
        backendSnapshotClock_.elapsed() > 3500 || !initialPoseSubscriberReady_)
        return false;
    // Preserve the AMCL path when the lidar backend is not running.
    if (backendPublisherCount_ == 0) return amclInitialPoseReady_;
    if (backendPublisherCount_ != 1 || amclInitialPoseReady_) return false;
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
    ++initialPoseRequestGeneration_;
    if (initialPoseProcess_) {
        auto *process = initialPoseProcess_;
        initialPoseProcess_ = nullptr;
        process->kill();
    }
    if (initialPoseRequestPending_ || initialPoseTransportPending_)
        initialPoseRequestText_ = tr("通信或连接已变化，本次结果未确认");
    else
        initialPoseRequestText_.clear();
    initialPoseRequestPending_ = false;
    initialPoseTransportPending_ = false;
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
        (!initialPoseTransportPending_ && !initialPoseRequestObserved_ && initialPoseRequestClock_.isValid() && initialPoseRequestClock_.elapsed() > 5000))) {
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
    else if (initialPoseTransportPending_ || initialPoseRequestPending_ || backendStatus_ == QLatin1String("relocalization_in_progress")) permission = tr("请求处理中，禁止重复发送");
    else if (backendPublisherCount_ == 1 && amclInitialPoseReady_) permission = tr("LIO 与 AMCL 同时订阅，禁止发送");
    else if (!initialPoseSubscriberReady_) permission = tr("initialpose 尚无订阅者");
    else if (!initialPoseSelected_ && ((backendPublisherCount_ == 0 && amclInitialPoseReady_) ||
        (backendPublisherCount_ == 1 && !amclInitialPoseReady_ &&
         (backendStatus_ == QLatin1String("waiting_initialpose") ||
          backendStatus_ == QLatin1String("localization_committed") ||
          backendStatus_ == QLatin1String("localization_failed") ||
          backendStatus_ == QLatin1String("localization_rejected") ||
          backendStatus_ == QLatin1String("localization_rejected_initialpose_range")))))
        permission = tr("后端允许提交；请先选取初始位姿");
    else permission = tr("当前后端状态不允许发送");
    initialPosePermissionLabel_->setText(permission);
    initialPosePermissionLabel_->setStyleSheet(allowed ? QStringLiteral("color:#177245;") : QStringLiteral("color:#666666;"));
    initialPoseRequestLabel_->setText(initialPoseRequestText_.isEmpty() ? tr("尚未发送定位请求") : initialPoseRequestText_);
    sendInitialPoseButton_->setEnabled(allowed);
}

QString MainWindow::currentMapFrame() const
{
    QString ns = namespaceEdit_ ? namespaceEdit_->text().trimmed() : QString();
    while (ns.startsWith(QLatin1Char('/'))) ns.remove(0, 1);
    while (ns.endsWith(QLatin1Char('/'))) ns.chop(1);
    return ns.isEmpty() ? QStringLiteral("map") : ns + QStringLiteral("/map");
}

void MainWindow::onNavigationGoalSelected(double x, double y, double yawRadians)
{
    networkX_->setValue(x);
    networkY_->setValue(y);
    networkYaw_->setValue(yawRadians * 180.0 / 3.14159265358979323846);
    navigationGoalSelected_ = true;
    const double snappedYaw = networkYaw_->value() * 3.14159265358979323846 / 180.0;
    view_->setNavigationGoalMarker(networkX_->value(), networkY_->value(), snappedYaw);
    navigationGoalStatus_->setText(tr("已选目标：x=%1, y=%2, z=%3 m，yaw=%4°（%5）")
        .arg(networkX_->value(), 0, 'f', 3).arg(networkY_->value(), 0, 'f', 3)
        .arg(networkZ_->value(), 0, 'f', 3).arg(networkYaw_->value(), 0, 'f', 2)
        .arg(currentMapFrame()));
    if (leftToolGrp_ && leftToolGrp_->button(kToolSelect))
        leftToolGrp_->button(kToolSelect)->click();
    appendOperationLog(tr("导航目标已选：map 坐标 (%1, %2, %3)，yaw %4°")
        .arg(networkX_->value(), 0, 'f', 3).arg(networkY_->value(), 0, 'f', 3)
        .arg(networkZ_->value(), 0, 'f', 3).arg(networkYaw_->value(), 0, 'f', 2));
}

void MainWindow::selectNavigationGoalTool()
{
    if (modeTabs_)
        modeTabs_->setCurrentIndex(2);
    if (canvasTabs_)
        canvasTabs_->setCurrentIndex(1);
    if (leftToolGrp_ && leftToolGrp_->button(kToolNavigationGoal))
        leftToolGrp_->button(kToolNavigationGoal)->click();
}

void MainWindow::cancelNavigationGoalSelection()
{
    navigationGoalSelected_ = false;
    view_->clearNavigationGoalMarker();
    navigationGoalStatus_->setText(tr("已取消选点；未发送导航目标"));
    if (leftToolGrp_ && leftToolGrp_->button(kToolSelect))
        leftToolGrp_->button(kToolSelect)->click();
}

void MainWindow::syncUndoRedoActions()
{
    if (!view_) return;
    if (actUndo_)
        actUndo_->setEnabled(view_->canUndoRaster());
    if (actRedo_)
        actRedo_->setEnabled(view_->canRedoRaster());
}


void MainWindow::updateLeftTool(int id)
{
    switch (id) {
    case kToolSelect:   view_->setTool(MapEditorView::Tool::Select); break;
    case kToolMeasure:  view_->setTool(MapEditorView::Tool::Measure); break;
    case kToolInitialPose: view_->setTool(MapEditorView::Tool::InitialPose); break;
    case kToolNavigationGoal:
        navigationGoalSelected_ = false;
        view_->clearNavigationGoalMarker();
        view_->setTool(MapEditorView::Tool::NavigationGoal);
        if (modeTabs_)
            modeTabs_->setCurrentIndex(2);
        if (navigationGoalStatus_)
            navigationGoalStatus_->setText(tr("选点模式：按下设位置，拖动设 yaw，松开完成；ESC 退出"));
        break;
    case kToolRasterPaint:  view_->setTool(MapEditorView::Tool::RasterPaint); break;
    case kToolRasterErase:  view_->setTool(MapEditorView::Tool::RasterErase); break;
    case kToolRasterUnscan: view_->setTool(MapEditorView::Tool::RasterUnscan); break;
    case kToolRasterMask:   view_->setTool(MapEditorView::Tool::RasterMask); break;
    default: break;
    }

    // 切换工具栏页面
    if (toolbarStack_) {
        toolbarStack_->setCurrentIndex(isRasterToolId(id) ? 1 : 0);
    }
    if (actTranslate_) actTranslate_->setEnabled(id != kToolNavigationGoal);
    if (actRotate_) actRotate_->setEnabled(id != kToolNavigationGoal);

    syncRasterFillVisibility();
    refreshToolLegend();
    syncUndoRedoActions();
}

void MainWindow::updateRasterShape(int id)
{
    switch (id) {
    case 0: view_->setRasterShape(MapEditorView::RasterShape::Point); break;
    case 1: view_->setRasterShape(MapEditorView::RasterShape::Line); break;
    case 2: view_->setRasterShape(MapEditorView::RasterShape::Rect); break;
    case 3: view_->setRasterShape(MapEditorView::RasterShape::Polygon); break;
    }
    syncRasterFillVisibility();
    refreshToolLegend();
}

void MainWindow::refreshToolLegend()
{
    if (!legendLabel_ || !leftToolGrp_)
        return;

    const int lid = leftToolGrp_->checkedId();
    const QString common =
        tr("\n%1 / %2 撤销/重做；滚轮缩放视图。")
            .arg(QKeySequence(QKeySequence::Undo).toString(QKeySequence::NativeText),
                 QKeySequence(QKeySequence::Redo).toString(QKeySequence::NativeText));

    if (isRasterToolId(lid)) {
        QString shapeName;
        switch (view_->rasterShape()) {
        case MapEditorView::RasterShape::Point:    shapeName = tr("单点（左键点击即绘）"); break;
        case MapEditorView::RasterShape::Line:     shapeName = tr("直线（左键拖拽）"); break;
        case MapEditorView::RasterShape::Rect:     shapeName = tr("矩形（左键拖拽，%1）").arg(view_->rasterFill() ? tr("填充") : tr("轮廓")); break;
        case MapEditorView::RasterShape::Polygon:  shapeName = tr("多边形（左键加点，右键撤销，中键提交，%1）").arg(view_->rasterFill() ? tr("填充") : tr("轮廓")); break;
        }
        QString toolName;
        switch (lid) {
        case kToolRasterPaint:  toolName = tr("障碍区"); break;
        case kToolRasterErase:  toolName = tr("橡皮"); break;
        case kToolRasterUnscan: toolName = tr("未知区"); break;
        case kToolRasterMask:   toolName = tr("禁区"); break;
        }
        legendLabel_->setText(
            tr("【%1】%2\n"
               "圆形光标代表笔刷大小。\n"
               "%3")
                .arg(toolName, shapeName, common));
        return;
    }

    switch (lid) {
    case kToolSelect:
        legendLabel_->setText(tr("【选择】拖动画布平移。\n"
                                 "%1").arg(common));
        return;
    case kToolMeasure:
        legendLabel_->setText(tr("【测距】左键按下并拖曳至另一点后松开，显示两点间直线距离（米）；约 5 秒后清除。\n%1").arg(common));
        return;
    case kToolInitialPose:
        legendLabel_->setText(tr("【选初始位置】在已导入的地图上按下并拖动：起点是 X/Y，箭头方向是朝向；在右侧设置 Z 后发送初始位姿。\n%1").arg(common));
        return;
    case kToolNavigationGoal:
        legendLabel_->setText(tr("【选取目标点】在 PCD/栅格俯视地图上按下确定位置，拖动确定 yaw，松开后确认目标；按 ESC 退出。PCD 仅提供几何预览；目标可达性、未知区域与路径碰撞由导航后端判断。按住空格可临时平移，滚轮缩放。\n%1").arg(common));
        return;
    default:
        legendLabel_->setText(tr("请选择左侧工具。"));
        return;
    }
}

// ---- 文件操作 ----

void MainWindow::onOpenFolder()
{
    const QString dir = QFileDialog::getExistingDirectory(this, tr("打开文件夹"));
    if (dir.isEmpty())
        return;

    selectMapDirectory(dir);
}

void MainWindow::loadSelectedPcdPreview()
{
    const QString selected = pcdPathEdit_->text().trimmed();
    if (selected.isEmpty())
        return;
    loadedRasterMapPath_.clear();
    view_->newProject();
    QString localPath = selected;
    if (remoteMode()) {
        const QString remotePath = navigationPath(selected);
        if (remotePath.isEmpty())
            return;
        const QString relative = QDir(remoteProjectEdit_->text().trimmed()).relativeFilePath(remotePath);
        // Locate the workspace containing this executable (build/ or install/),
        // independently of the shell's current working directory.
        QDir project(QCoreApplication::applicationDirPath());
        while (!QFileInfo(project.filePath(QStringLiteral("launch_real.sh"))).isFile() ||
               !QFileInfo(project.filePath(QStringLiteral("src/robot_launch"))).isDir()) {
            if (!project.cdUp()) {
                appendOperationLog(tr("找不到本機專案根目錄，無法載入對應的 PCD 預覽"));
                return;
            }
        }
        localPath = project.filePath(relative);
        const QString canonicalRoot = project.canonicalPath();
        const QString canonicalFile = QFileInfo(localPath).canonicalFilePath();
        if (canonicalFile.isEmpty() || !QFileInfo(localPath).isFile()) {
            appendOperationLog(tr("本機對應 PCD 不存在：%1；請將地圖放在本機專案相同的相對路徑下")
                .arg(localPath));
            return;
        }
        if (!canonicalFile.startsWith(canonicalRoot + QLatin1Char('/'))) {
            appendOperationLog(tr("本機 PCD 路徑超出專案目錄：%1").arg(localPath));
            return;
        }
    }
    QString error;
    if (!view_->loadPcdMap(localPath, &error)) {
        appendOperationLog(tr("PCD 預覽載入失敗：%1").arg(error));
        return;
    }
    if (actShowPcd_)
        actShowPcd_->setChecked(true);
    view_->setShowPcd(true);
    appendOperationLog(tr("已顯示本機 PCD 地圖：%1").arg(localPath));
}

void MainWindow::browseRemoteMapDirectory()
{
    QDialog dialog(this);
    dialog.setWindowTitle(tr("選擇遠端地圖目錄"));
    dialog.resize(620, 460);
    auto *layout = new QVBoxLayout(&dialog);
    auto *rootLabel = new QLabel(tr("專案根目錄：%1").arg(remoteProjectEdit_->text().trimmed()));
    rootLabel->setWordWrap(true);
    layout->addWidget(rootLabel);
    auto *toolbar = new QHBoxLayout;
    auto *rootButton = new QPushButton(tr("專案根目錄"));
    auto *upButton = new QPushButton(tr("上一級"));
    auto *refreshButton = new QPushButton(tr("重新整理"));
    toolbar->addWidget(rootButton);
    toolbar->addWidget(upButton);
    toolbar->addWidget(refreshButton);
    toolbar->addStretch();
    layout->addLayout(toolbar);
    auto *pathLabel = new QLabel;
    pathLabel->setTextFormat(Qt::PlainText);
    pathLabel->setWordWrap(true);
    layout->addWidget(pathLabel);
    auto *directories = new QListWidget;
    layout->addWidget(directories);
    auto *status = new QLabel(tr("雙擊資料夾進入，或選擇目前目錄。"));
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    layout->addWidget(status);
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    auto *selectButton = buttons->button(QDialogButtonBox::Ok);
    selectButton->setText(tr("選擇目前目錄"));
    selectButton->setEnabled(false);
    layout->addWidget(buttons);

    QProcess process;
    QTimer timeout;
    timeout.setSingleShot(true);
    QString currentDirectory;
    bool timedOut = false;
    const QString project = remoteProjectEdit_->text().trimmed();
    // Return one level only. Resolve symlinks on the remote host and reject
    // entries outside the project; JSON preserves spaces/newlines in names.
    const QString script = QString::fromUtf8(R"PY(
import json, pathlib, sys
root = pathlib.Path(sys.argv[1]).expanduser().resolve(strict=True)
current = (root / sys.argv[2]).resolve(strict=True)
current.relative_to(root)
entries = []
for entry in current.iterdir():
    try:
        resolved = entry.resolve(strict=True)
        relative = resolved.relative_to(root)
        if resolved.is_dir():
            entries.append({'name': entry.name, 'path': str(relative)})
    except (OSError, ValueError, RuntimeError):
        continue
print(json.dumps({'path': str(current.relative_to(root)),
                  'directories': sorted(entries, key=lambda e: e['name'].casefold())}))
)PY");
    auto setBusy = [&](bool busy) {
        directories->setEnabled(!busy);
        rootButton->setEnabled(!busy);
        refreshButton->setEnabled(!busy);
        upButton->setEnabled(!busy && !currentDirectory.isEmpty() && currentDirectory != QLatin1String("."));
        selectButton->setEnabled(!busy && !currentDirectory.isEmpty());
    };
    auto loadDirectory = [&](const QString &relative) {
        setBusy(true);
        timedOut = false;
        status->setText(tr("正在讀取遠端目錄…"));
        const QString command = QStringLiteral("python3 -c %1 %2 %3")
            .arg(shellQuote(script), shellQuote(project), shellQuote(relative));
        process.start(QStringLiteral("ssh"), sshArguments(command));
        timeout.start(12000);
    };
    connect(&timeout, &QTimer::timeout, &dialog, [&] {
        timedOut = true;
        process.kill();
    });
    connect(&process, &QProcess::errorOccurred, &dialog, [&](QProcess::ProcessError error) {
        if (error != QProcess::FailedToStart)
            return;
        timeout.stop();
        setBusy(false);
        status->setText(tr("無法啟動 SSH：%1").arg(process.errorString()));
    });
    connect(&process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
            &dialog, [&](int code, QProcess::ExitStatus exitStatus) {
        timeout.stop();
        if (exitStatus != QProcess::NormalExit || code != 0) {
            status->setText(timedOut ? tr("讀取逾時，請重新整理。") :
                tr("讀取失敗：%1").arg(QString::fromUtf8(process.readAllStandardError()).trimmed()));
            process.readAllStandardOutput();
            setBusy(false);
            return;
        }
        QJsonParseError error;
        const auto document = QJsonDocument::fromJson(process.readAllStandardOutput(), &error);
        process.readAllStandardError();
        const auto object = document.object();
        if (error.error != QJsonParseError::NoError || !object.value("path").isString() ||
            !object.value("directories").isArray()) {
            status->setText(tr("遠端目錄回應格式錯誤。"));
            setBusy(false);
            return;
        }
        currentDirectory = object.value("path").toString();
        pathLabel->setText(tr("目前目錄：%1").arg(currentDirectory));
        directories->clear();
        for (const auto &value : object.value("directories").toArray()) {
            const auto entry = value.toObject();
            auto *item = new QListWidgetItem(entry.value("name").toString(), directories);
            item->setData(Qt::UserRole, entry.value("path").toString());
        }
        status->setText(directories->count() == 0 ? tr("此目錄沒有子目錄，可直接選擇目前目錄。") :
                        tr("雙擊資料夾進入，或選擇目前目錄。"));
        setBusy(false);
    });
    connect(directories, &QListWidget::itemActivated, &dialog, [&](QListWidgetItem *item) {
        loadDirectory(item->data(Qt::UserRole).toString());
    });
    connect(rootButton, &QPushButton::clicked, &dialog, [&] { loadDirectory(QStringLiteral(".")); });
    connect(refreshButton, &QPushButton::clicked, &dialog, [&] {
        loadDirectory(currentDirectory.isEmpty() ? QStringLiteral(".") : currentDirectory);
    });
    connect(upButton, &QPushButton::clicked, &dialog, [&] {
        loadDirectory(QDir::cleanPath(currentDirectory + QStringLiteral("/..")));
    });
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    QString initial = QDir::cleanPath(mapDirectoryEdit_->text().trimmed());
    if (initial.isEmpty() || QDir::isAbsolutePath(initial) || initial == QLatin1String("..") ||
        initial.startsWith(QStringLiteral("../")))
        initial = QStringLiteral(".");
    loadDirectory(initial);
    const bool accepted = dialog.exec() == QDialog::Accepted;
    timeout.stop();
    // The modal dialog owns callbacks capturing stack state; stop SSH before
    // leaving this scope, including when Cancel is pressed during a request.
    process.disconnect(&dialog);
    if (process.state() != QProcess::NotRunning) {
        process.kill();
        process.waitForFinished(1000);
    }
    if (accepted && !currentDirectory.isEmpty())
        selectMapDirectory(currentDirectory);
}

void MainWindow::selectMapDirectory(const QString &directory)
{
    const QString dir = QDir::cleanPath(directory.trimmed());
    if (dir.isEmpty())
        return;

    if (remoteMode()) {
        if (!requireRemoteConnection())
            return;
        if (QDir::isAbsolutePath(dir) || dir == QLatin1String("..") ||
            dir.startsWith(QStringLiteral("../"))) {
            appendOperationLog(tr("遠端地圖目錄必須是遠端項目內的相對路徑"));
            return;
        }
        const QString project = shellQuote(remoteProjectEdit_->text().trimmed());
        const QString relativeDirectory = shellQuote(dir);
        const QString command = QStringLiteral(
            "cd %1 && find %2 -maxdepth 1 -type f \\( -name '*.pcd' -o "
            "-name '*.pickle' -o -name 'map.yaml' \\) -printf '%f\\n' | sort")
            .arg(project, relativeDirectory);
        QProcess process;
        process.start(QStringLiteral("ssh"), sshArguments(command));
        if (!process.waitForStarted(2500)) {
            appendOperationLog(tr("讀取遠端地圖目錄失敗：%1").arg(process.errorString()));
            return;
        }
        if (!process.waitForFinished(12000)) {
            process.kill();
            process.waitForFinished(1000);
            appendOperationLog(tr("讀取遠端地圖目錄逾時"));
            return;
        }
        if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0) {
            appendOperationLog(tr("讀取遠端地圖目錄失敗：%1")
                .arg(QString::fromUtf8(process.readAllStandardError()).trimmed()));
            return;
        }
        const QStringList files = QString::fromUtf8(process.readAllStandardOutput())
            .split(QLatin1Char('\n'), Qt::SkipEmptyParts);
        mapDirectoryEdit_->setText(dir);
        pcdPathEdit_->clear();
        tomogramPathEdit_->clear();
        loadedRasterMapPath_.clear();
        view_->newProject();

        for (const QString &preferred : {QStringLiteral("optimized_map.pcd"),
                 QStringLiteral("map.pcd"), QStringLiteral("static_map.pcd")}) {
            if (files.contains(preferred)) {
                pcdPathEdit_->setText(QDir(dir).filePath(preferred));
                break;
            }
        }
        if (pcdPathEdit_->text().isEmpty()) {
            QStringList pcdFiles;
            for (const QString &file : files)
                if (file.endsWith(QStringLiteral(".pcd"), Qt::CaseInsensitive))
                    pcdFiles.append(file);
            if (pcdFiles.size() == 1)
                pcdPathEdit_->setText(QDir(dir).filePath(pcdFiles.front()));
            else if (pcdFiles.size() > 1)
                appendOperationLog(tr("遠端目錄中有多個 PCD，請在路徑欄填寫項目內相對路徑"));
        }
        QStringList tomogramFiles;
        for (const QString &file : files)
            if (file.endsWith(QStringLiteral(".pickle"), Qt::CaseInsensitive))
                tomogramFiles.append(file);
        if (tomogramFiles.size() == 1)
            tomogramPathEdit_->setText(QDir(dir).filePath(tomogramFiles.front()));
        else if (tomogramFiles.size() > 1)
            appendOperationLog(tr("遠端目錄中有多個 .pickle 層析地圖，請手動填寫項目內相對路徑"));

        appendOperationLog(tr("已選擇遠端項目內地圖目錄：%1；找到 %2 個相關地圖文件")
            .arg(dir).arg(files.size()));
        if (!pcdPathEdit_->text().isEmpty())
            loadSelectedPcdPreview();
        return;
    }

    const QDir d(dir);
    int loaded = 0;
    mapDirectoryEdit_->setText(dir);
    pcdPathEdit_->clear();
    tomogramPathEdit_->clear();
    loadedRasterMapPath_.clear();
    view_->newProject();

    const QStringList pcdNames{QStringLiteral("optimized_map.pcd"), QStringLiteral("map.pcd"),
                               QStringLiteral("static_map.pcd")};
    QString pcdPath;
    for (const QString &name : pcdNames) {
        const QString path = d.filePath(name);
        if (!QFileInfo(path).isFile())
            continue;
        pcdPath = path;
        break;
    }
    if (pcdPath.isEmpty()) {
        const QStringList candidates = d.entryList({QStringLiteral("*.pcd")}, QDir::Files, QDir::Name);
        if (candidates.size() == 1)
            pcdPath = d.filePath(candidates.front());
        else if (candidates.size() > 1)
            appendOperationLog(tr("目录中有多个 PCD，无法自动判断；请手动编辑 PCD 地图路径"));
    }
    if (!pcdPath.isEmpty()) {
        pcdPathEdit_->setText(QFileInfo(pcdPath).absoluteFilePath());
        QString err;
        if (view_->loadPcdMap(pcdPath, &err)) {
            ++loaded;
        } else {
            appendOperationLog(tr("PCD 地图加载失败：%1").arg(err));
        }
    }

    const QStringList tomogramCandidates = d.entryList({QStringLiteral("*.pickle")}, QDir::Files, QDir::Name);
    if (tomogramCandidates.size() == 1) {
        tomogramPathEdit_->setText(d.filePath(tomogramCandidates.front()));
    } else if (tomogramCandidates.size() > 1) {
        appendOperationLog(tr("目录中有多个 .pickle 层析地图，无法自动判断；请手动编辑层析地图路径"));
    }

    // Load the sibling grid after PCD because selecting a new PCD clears any
    // unrelated raster layer to prevent its free cells from authorizing goals.
    const QString rasterYaml = d.filePath(QStringLiteral("map.yaml"));
    if (QFile::exists(rasterYaml)) {
        QString err;
        if (view_->loadRasterMap(rasterYaml, &err)) {
            loadedRasterMapPath_ = QFileInfo(rasterYaml).absoluteFilePath();
            loaded++;
        } else {
            appendOperationLog(tr("栅格地图加载失败: %1").arg(err));
        }
    }

    if (loaded == 0)
        appendOperationLog(tr("文件夹中未找到 map.yaml 或可识别的 PCD 地图: %1").arg(dir));
    else
        appendOperationLog(tr("从文件夹加载完成: %1（%2 项）").arg(dir).arg(loaded));
}

void MainWindow::onOpenRasterMap()
{
    const QString path = QFileDialog::getOpenFileName(this, tr("打开栅格地图 YAML"), {},
                                                      tr("YAML (*.yaml *.yml);;All (*)"));
    if (path.isEmpty())
        return;
    QString err;
    if (!view_->loadRasterMap(path, &err)) {
        QMessageBox::warning(this, tr("打开栅格地图失败"), err.isEmpty() ? tr("未知错误") : err);
        appendOperationLog(tr("打开栅格地图失败：%1").arg(err.isEmpty() ? tr("未知错误") : err));
    } else {
        loadedRasterMapPath_ = QFileInfo(path).absoluteFilePath();
        mapDirectoryEdit_->setText(QFileInfo(path).absolutePath());
    }
}

void MainWindow::onOpenPcdMap()
{
    const QString path = QFileDialog::getOpenFileName(this, tr("打开 PCD 点云地图"), {},
                                                      tr("PCD 点云 (*.pcd);;All (*)"));
    if (path.isEmpty())
        return;
    QString error;
    if (!view_->loadPcdMap(path, &error)) {
        QMessageBox::warning(this, tr("打开 PCD 地图失败"), error);
        appendOperationLog(tr("打开 PCD 地图失败：%1").arg(error));
        return;
    }
    loadedRasterMapPath_.clear();
    pcdPathEdit_->setText(path);
    const QString directory = QFileInfo(path).absolutePath();
    mapDirectoryEdit_->setText(directory);
    const QString siblingYaml = QDir(directory).filePath(QStringLiteral("map.yaml"));
    if (QFileInfo(siblingYaml).isFile()) {
        QString gridError;
        if (view_->loadRasterMap(siblingYaml, &gridError)) {
            loadedRasterMapPath_ = QFileInfo(siblingYaml).absoluteFilePath();
            appendOperationLog(tr("已加载同目录栅格地图：%1").arg(siblingYaml));
        } else
            appendOperationLog(tr("同目录栅格地图加载失败：%1").arg(gridError));
    }
}

void MainWindow::onSaveRasterMap()
{
    if (!view_->hasRasterMap()) {
        QMessageBox::information(this, tr("保存栅格地图"), tr("没有已加载的栅格地图。"));
        return;
    }
    const QString dir = QFileDialog::getExistingDirectory(this, tr("选择保存目录"));
    if (dir.isEmpty())
        return;
    bool ok = false;
    const QString pgmName = QInputDialog::getText(this, tr("PGM 文件名"), tr("请输入 PGM 文件名:"),
                                                   QLineEdit::Normal, QStringLiteral("map.pgm"), &ok);
    if (!ok || pgmName.isEmpty())
        return;
    QString err;
    if (!view_->saveRasterMap(dir, pgmName, &err)) {
        QMessageBox::warning(this, tr("保存失败"), err);
        appendOperationLog(tr("保存栅格地图失败：%1").arg(err));
    }
}

void MainWindow::onSaveMask()
{
    if (!view_->hasRasterMap()) {
        QMessageBox::information(this, tr("保存禁区"), tr("没有已加载的栅格地图。"));
        return;
    }
    const QString dir = QFileDialog::getExistingDirectory(this, tr("选择保存目录"));
    if (dir.isEmpty())
        return;
    bool ok = false;
    const QString pgmName = QInputDialog::getText(this, tr("PGM 文件名"), tr("请输入禁区 PGM 文件名:"),
                                                   QLineEdit::Normal, QStringLiteral("keepout.pgm"), &ok);
    if (!ok || pgmName.isEmpty())
        return;
    QString err;
    if (!view_->saveMaskMap(dir, pgmName, &err)) {
        QMessageBox::warning(this, tr("保存失败"), err);
        appendOperationLog(tr("保存禁区失败：%1").arg(err));
    }
}

void MainWindow::onRasterStateChanged()
{
    if (yamlPreview_ && view_) {
        const RosMapYaml y = view_->rasterYaml();
        yamlPreview_->setPlainText(y.rawText.isEmpty()
                                       ? tr("（无栅格数据）")
                                       : y.rawText);
    }
}

void MainWindow::syncRasterFillVisibility()
{
    if (!rasterFillCheck_ || !view_)
        return;
    const int lid = leftToolGrp_ ? leftToolGrp_->checkedId() : -1;
    const bool isEraser = (lid == kToolRasterErase);
    const auto shape = view_->rasterShape();
    const bool isAreaShape = (shape == MapEditorView::RasterShape::Rect ||
                               shape == MapEditorView::RasterShape::Polygon);
    // 橡皮时隐藏（自动填充），单点/直线时隐藏，其他工具+矩形/多边形时显示
    const bool show = !isEraser && isAreaShape;
    rasterFillCheck_->setVisible(show);
    if (!show)
        view_->setRasterFill(false);
}

void MainWindow::appendOperationLog(const QString &message)
{
    appendLog(tr("编辑器"), 20, message);
}

bool MainWindow::logMatchesFilter(const LogEntry &entry) const
{
    if (logNodeCombo_ && !logNodeCombo_->currentData().toString().isEmpty() &&
        logNodeCombo_->currentData().toString() != entry.source)
        return false;
    const int selectedLevel = logLevelCombo_ ? logLevelCombo_->currentData().toInt() : 0;
    return selectedLevel == 0 || (selectedLevel == 40 ? entry.level >= 40 : entry.level == selectedLevel);
}

void MainWindow::refreshLogDisplay()
{
    if (!opLogEdit_)
        return;
    QStringList lines;
    lines.reserve(logEntries_.size());
    for (const auto &entry : logEntries_) {
        if (logMatchesFilter(entry))
            lines.append(entry.line);
    }
    opLogEdit_->setPlainText(lines.join(QLatin1Char('\n')));
    opLogEdit_->verticalScrollBar()->setValue(opLogEdit_->verticalScrollBar()->maximum());
}

void MainWindow::appendLog(const QString &source, int level, const QString &message)
{
    const QString key = source.trimmed().isEmpty() ? tr("未知节点") : source.trimmed();
    if (matchesLogSource(key, stoppedLogSources_))
        return;
    if (logNodeCombo_ && logNodeCombo_->findData(key) < 0) {
        const QSignalBlocker blocker(logNodeCombo_);
        int position = 1;
        while (position < logNodeCombo_->count() &&
               QString::localeAwareCompare(logNodeCombo_->itemText(position), key) < 0)
            ++position;
        logNodeCombo_->insertItem(position, key, key);
    }
    const QString levelName = level >= 40 ? QStringLiteral("ERROR")
        : level >= 30 ? QStringLiteral("WARN")
        : level >= 20 ? QStringLiteral("INFO") : QStringLiteral("DEBUG");
    const QString line = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss ")) +
        QStringLiteral("[%1] [%2] ").arg(levelName, key) + message;
    const LogEntry entry{key, level, line};
    logEntries_.append(entry);
    // Keep DEBUG from consuming the entire shared history. The display has
    // its own 3000-block limit; this cap protects INFO/WARN on filter changes.
    if (level == 10 && std::count_if(logEntries_.cbegin(), logEntries_.cend(),
            [](const LogEntry &e) { return e.level == 10; }) > 1000) {
        for (int i = 0; i < logEntries_.size(); ++i) {
            if (logEntries_[i].level == 10) { logEntries_.removeAt(i); break; }
        }
    }
    if (logEntries_.size() > 3000)
        logEntries_.remove(0);
    if (!opLogEdit_ || !logMatchesFilter(entry))
        return;
    QScrollBar *scrollBar = opLogEdit_->verticalScrollBar();
    const int scrollPosition = scrollBar->value();
    const bool followLatest = scrollPosition >= scrollBar->maximum() - 1;
    opLogEdit_->appendPlainText(line);
    scrollBar->setValue(followLatest ? scrollBar->maximum() : scrollPosition);
}

void MainWindow::removeLogsForStoppedNodes(const QStringList &nodeNames)
{
    if (nodeNames.isEmpty())
        return;
    for (const QString &nodeName : nodeNames)
        if (!stoppedLogSources_.contains(nodeName))
            stoppedLogSources_.append(nodeName);
    const QString selectedSource = logNodeCombo_ ? logNodeCombo_->currentData().toString() : QString();
    for (int i = logEntries_.size() - 1; i >= 0; --i) {
        if (matchesLogSource(logEntries_[i].source, nodeNames))
            logEntries_.removeAt(i);
    }
    if (logNodeCombo_) {
        const QSignalBlocker blocker(logNodeCombo_);
        for (int i = logNodeCombo_->count() - 1; i > 0; --i) {
            if (matchesLogSource(logNodeCombo_->itemData(i).toString(), nodeNames))
                logNodeCombo_->removeItem(i);
        }
        if (matchesLogSource(selectedSource, nodeNames))
            logNodeCombo_->setCurrentIndex(0);
    }
    refreshLogDisplay();
}

MainWindow::~MainWindow()
{
    ++initialPoseRequestGeneration_;
    if (initialPoseProcess_) {
        initialPoseProcess_->disconnect(this);
        initialPoseProcess_->kill();
        initialPoseProcess_->waitForFinished(1000);
        initialPoseProcess_ = nullptr;
    }
    stopLocalRviz();
    stopMode();
    if (remoteTelemetry_) {
        qint64 groupId = remoteTelemetry_->processId();
        stopProcessGroup(remoteTelemetry_, groupId, 1000);
    }
    if (saveProcess_ &&
        (saveProcess_->state() != QProcess::NotRunning || saveProcessGroupId_ > 0))
        stopProcessGroup(saveProcess_, saveProcessGroupId_, 1000);
    // Disconnect before waiting: finished handlers otherwise mutate the list.
    for (auto *process : navigationGoalProcesses_) {
        process->disconnect(this);
        if (process->state() != QProcess::NotRunning) {
            process->terminate();
            if (!process->waitForFinished(1000)) {
                process->kill();
                process->waitForFinished(1000);
            }
        }
    }
    navigationGoalProcesses_.clear();
    navigationGoalProcess_ = nullptr;
}

bool MainWindow::remoteMode() const
{
    return connectionMode_ && connectionMode_->currentIndex() == 1;
}

QStringList MainWindow::sshArguments(const QString &command, bool tty) const
{
    QStringList args{QStringLiteral("-o"), QStringLiteral("BatchMode=yes"),
            QStringLiteral("-o"), QStringLiteral("ConnectTimeout=5"),
            QStringLiteral("-o"), QStringLiteral("ServerAliveInterval=5"),
            QStringLiteral("-o"), QStringLiteral("ServerAliveCountMax=3"),
            QStringLiteral("-p"), sshPortEdit_->text().trimmed(),
            sshUserEdit_->text().trimmed() + QLatin1Char('@') + sshHostEdit_->text().trimmed(),
            QStringLiteral("bash -lc ") + shellQuote(command)};
    if (tty) args.prepend(QStringLiteral("-tt"));
    return args;
}

QString MainWindow::navigationPath(const QString &path)
{
    QString selectedPath = path.trimmed();
    if (!remoteMode())
        return selectedPath;

    const QString projectRoot = QDir::cleanPath(remoteProjectEdit_->text().trimmed());
    if (projectRoot.isEmpty() || !QDir::isAbsolutePath(projectRoot))
        return {};
    if (QDir::isAbsolutePath(selectedPath)) {
        selectedPath = QDir::cleanPath(selectedPath);
        if (selectedPath == projectRoot)
            selectedPath = QStringLiteral(".");
        else if (selectedPath.startsWith(projectRoot + QLatin1Char('/')))
            selectedPath = selectedPath.mid(projectRoot.size() + 1);
        else {
            appendOperationLog(tr("遠端路徑必須位於項目目錄內，請改填項目相對路徑：%1")
                .arg(selectedPath));
            return {};
        }
    }
    selectedPath = QDir::cleanPath(selectedPath);
    if (selectedPath == QLatin1String("..") || selectedPath.startsWith(QStringLiteral("../")) ||
        QDir::isAbsolutePath(selectedPath)) {
        appendOperationLog(tr("遠端路徑不能離開項目目錄：%1").arg(path));
        return {};
    }
    return selectedPath == QLatin1String(".") ? projectRoot : QDir(projectRoot).filePath(selectedPath);
}

// The robot's ~/.bashrc leaves the DDS middleware untouched for non-interactive
// shells (it returns at the "if not running interactively" guard), so commands
// sent over ssh with `bash -lc` never inherit it. Reproduce the
// "codex-go2w-dog-dds" block from ~/.bashrc explicitly: the navigation stack
// must use the same middleware and network interface as the hardware stack
// started by hardware.launch.py.
//
// The third-party workspace matters as much as the middleware choice: fast_lio
// subscribes to unitree_go messages, and rosidl resolves the serialization
// library by bare file name (dlopen without a path), so unitree_go only works
// through the RUNPATH of the binary when LD_LIBRARY_PATH also carries its lib
// directory. Without it rcl reports "type_support is null" under CycloneDDS
// (libunitree_go__rosidl_typesupport_introspection_cpp.so) or a missing
// libunitree_go__rosidl_typesupport_fastrtps_cpp.so under Fast DDS, and
// fast_lio aborts at subscription time.
// Keep this in sync with ~/.bashrc on the robot.
QString MainWindow::remoteDdsEnvironment() const
{
    return QStringLiteral(
               "export RMW_IMPLEMENTATION=\"${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}\" && "
               "export GO2W_NET_IFACE=\"${GO2W_NET_IFACE:-%1}\" && "
               "if [[ -r /sys/class/net/$GO2W_NET_IFACE/carrier && "
               "\"$(cat /sys/class/net/$GO2W_NET_IFACE/carrier)\" == 1 ]]; then "
               "export CYCLONEDDS_URI=\"file://$HOME/cyclonedds-dog.xml\"; "
               "else "
               "export CYCLONEDDS_URI=\"file://$HOME/cyclonedds-wifi.xml\"; "
               "fi && "
               "_unitree_setup=\"$HOME/ww/3rd/unitree_ros2/cyclonedds_ws/install/local_setup.bash\" && "
               "if [[ -r \"$_unitree_setup\" ]]; then source \"$_unitree_setup\"; fi && "
               "unset _unitree_setup && ")
        .arg(QStringLiteral("enxc8a362614784"));
}

QString MainWindow::remoteRosCommand(const QStringList &args) const
{
    QStringList quoted;
    for (const QString &arg : args)
        quoted << shellQuote(arg);
    const QString project = shellQuote(remoteProjectEdit_->text().trimmed());
    const QString domain = remoteDomainEdit_->text().trimmed().isEmpty() ? QString() :
        QStringLiteral("export ROS_DOMAIN_ID=%1 && ").arg(shellQuote(remoteDomainEdit_->text().trimmed()));
    return QStringLiteral("cd %1 && %2 %3 source /opt/ros/humble/setup.bash && "
                          "source install_teb/setup.bash && exec ros2 %4")
        .arg(project, domain, remoteDdsEnvironment(), quoted.join(QLatin1Char(' ')));
}

void MainWindow::startRosProcess(QProcess *process, const QStringList &args)
{
    if (remoteMode())
        startInProcessGroup(process, QStringLiteral("ssh"), sshArguments(remoteRosCommand(args), true));
    else
        startInProcessGroup(process, QStringLiteral("ros2"), args);
}

void MainWindow::stopRemoteNavigationProcesses()
{
    if (!remoteMode())
        return;
    if (!remoteConnected_) {
        appendOperationLog(tr("遠端未連線，無法按進程名清理遠端導航節點"));
        return;
    }

    const QString ns = namespaceEdit_->text().trimmed();
    if (ns.isEmpty()) {
        appendOperationLog(tr("機器人 namespace 為空，跳過遠端進程清理"));
        return;
    }

    // Match known navigation/mapping node executable names plus this project's
    // real.launch.py root. Namespace matching keeps other robots on the same
    // device untouched while still finding orphaned processes from older runs.
    const QString script = QStringLiteral(R"PY(
import os
import signal
import time

namespace = os.environ['MAP_EDITOR_ROBOT_NAMESPACE'].strip('/')
namespace_arg = '__ns:=/' + namespace
# Hardware belongs to outdoor-real.service. Never add go2w_driver_node,
# livox_ros_driver2_node, mavros_node or mavros_global_rate here, including
# for orphan-process cleanup.
node_names = {
    'static_transform_publisher', 'input_bridge_node', 'controller_server',
    'planner_server', 'net_navigator_node', 'straight_planner_node',
    'map_server', 'amcl', 'fastlio_mapping', 'lio_backend_node',
    'slam_occupancy_grid_node', 'map_to_odom_tf_adapter', 'cloud_to_scan',
    'lifecycle_manager', 'twist_mux', 'remote_override_node',
    'localization_readiness', 'navigation_velocity_gate', 'co_search_executor',
    'odom_relay', 'auto_set_gp_origin', 'pipeline_dispatcher',
    'point_goal_executor', 'patrol_node', 'multi_point_executor',
    'target_inspection_executor', 'search_inspection_executor',
    'search_target_visitor', 'mqtt_task_gateway', 'tomogram_planner',
    'task_coordinator_v2', 'simulation_target_marker',
}

def matches(pid):
    if pid in (os.getpid(), os.getppid()):
        return False
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as stream:
            argv = [part.decode(errors='ignore') for part in stream.read().split(b'\0') if part]
        with open(f'/proc/{pid}/comm', encoding='utf-8') as stream:
            comm = stream.read().strip()
        with open(f'/proc/{pid}/stat', encoding='utf-8') as stream:
            state = stream.read().split(') ', 1)[1].split(' ', 1)[0]
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return False
    if state == 'Z':
        return False
    has_namespace = namespace_arg in argv or ('robot_namespace:=' + namespace) in argv
    is_launch = ('launch' in argv and 'robot_launch' in argv and
                 'real.launch.py' in argv and ('robot_namespace:=' + namespace) in argv)
    if is_launch:
        return True
    if not has_namespace:
        return False
    names = {comm}
    names.update(os.path.basename(arg) for arg in argv)
    return bool(names & node_names)

def matching_pids():
    found = []
    for entry in os.listdir('/proc'):
        if entry.isdigit() and matches(int(entry)):
            found.append(int(entry))
    return found

def describe(pid):
    try:
        with open(f'/proc/{pid}/comm', encoding='utf-8') as stream:
            name = stream.read().strip()
        with open(f'/proc/{pid}/cmdline', 'rb') as stream:
            argv = [part.decode(errors='ignore') for part in stream.read().split(b'\0') if part]
        detail = ' '.join(argv)
        return name + '(' + str(pid) + ')' + (': ' + detail if detail else '')
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return 'pid(' + str(pid) + ')'

def logger_name(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as stream:
            argv = [part.decode(errors='ignore') for part in stream.read().split(b'\0') if part]
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return ''
    node = ''
    node_ns = ''
    for arg in argv:
        if arg.startswith('__node:='):
            node = arg.split(':=', 1)[1]
        elif arg.startswith('__ns:='):
            node_ns = arg.split(':=', 1)[1].strip('/')
    return (node_ns.replace('/', '.') + '.' if node_ns else '') + node if node else ''

initial = matching_pids()
initial_nodes = {logger_name(pid) for pid in initial if logger_name(pid)}
for sig, delay in ((signal.SIGINT, 1.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 0.0)):
    targets = matching_pids()
    if not targets:
        break
    for pid in targets:
        try:
            os.kill(pid, sig)
        except (ProcessLookupError, PermissionError):
            pass
    if delay:
        time.sleep(delay)
remaining = matching_pids()
stopped_count = len(initial) - len(set(initial) & set(remaining))
remaining_nodes = {logger_name(pid) for pid in remaining if logger_name(pid)}
stopped_nodes = initial_nodes - remaining_nodes
# The launch process may already have been stopped by the caller, leaving no
# initial PID to inspect. Confirm FAST-LIO absence independently of that list.
fastlio_loggers = set()
for entry in os.listdir('/proc'):
    if not entry.isdigit():
        continue
    try:
        with open(f'/proc/{entry}/cmdline', 'rb') as stream:
            argv = [part.decode(errors='ignore') for part in stream.read().split(b'\0') if part]
        if any(os.path.basename(arg) == 'fastlio_mapping' for arg in argv):
            fastlio_loggers.add(logger_name(int(entry)))
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        continue
fastlio_node = namespace.replace('/', '.') + '.fast_lio'
if fastlio_node not in fastlio_loggers:
    stopped_nodes.add(fastlio_node)
# FAST-LIO's explicit loggers are not namespaced. Preserve them if another
# robot still runs FAST-LIO on this host.
if not fastlio_loggers:
    stopped_nodes.add('fast_lio')
stopped_nodes = sorted(stopped_nodes)
print('stopped_count=' + str(stopped_count))
print('remaining_processes=' + ('; '.join(describe(pid) for pid in remaining) if remaining else 'none'))
print('stopped_nodes=' + ','.join(stopped_nodes))
print('remaining_nodes=' + ','.join(sorted(remaining_nodes)))
sys_exit = 1 if remaining else 0
raise SystemExit(sys_exit)
)PY");
    const QString command = QStringLiteral("MAP_EDITOR_ROBOT_NAMESPACE=%1 python3 -c %2")
        .arg(shellQuote(ns), shellQuote(script));
    QProcess process;
    process.start(QStringLiteral("ssh"), sshArguments(command));
    if (!process.waitForStarted(2500)) {
        appendOperationLog(tr("遠端進程清理無法啟動：%1").arg(process.errorString()));
        return;
    }
    if (!process.waitForFinished(12000)) {
        process.kill();
        process.waitForFinished(1000);
        appendOperationLog(tr("遠端進程名清理逾時；請檢查 SSH 連線及遠端進程"));
        return;
    }
    const QString output = QString::fromUtf8(process.readAllStandardOutput()).trimmed();
    const QString error = QString::fromUtf8(process.readAllStandardError()).trimmed();
    QStringList stoppedNodes;
    QStringList remainingNodes;
    bool haveStoppedNodes = false;
    bool haveRemainingNodes = false;
    for (const QString &line : output.split(QLatin1Char('\n'), Qt::SkipEmptyParts)) {
        if (line.startsWith(QStringLiteral("stopped_nodes="))) {
            haveStoppedNodes = true;
            stoppedNodes = line.mid(QStringLiteral("stopped_nodes=").size())
                .split(QLatin1Char(','), Qt::SkipEmptyParts);
        } else if (line.startsWith(QStringLiteral("remaining_nodes="))) {
            haveRemainingNodes = true;
            remainingNodes = line.mid(QStringLiteral("remaining_nodes=").size())
                .split(QLatin1Char(','), Qt::SkipEmptyParts);
        }
    }
    // A failed SSH command is not evidence that a node has stopped.
    if (haveStoppedNodes && haveRemainingNodes && process.exitStatus() == QProcess::NormalExit) {
        for (const QString &source : navigationProcessLogSources_)
            if (!matchesLogSource(source, remainingNodes) && !stoppedNodes.contains(source) &&
                !(source == QLatin1String("fast_lio") || source.startsWith(QStringLiteral("fast_lio."))))
                stoppedNodes.append(source);
        removeLogsForStoppedNodes(stoppedNodes);
        for (int i = navigationProcessLogSources_.size() - 1; i >= 0; --i)
            if (matchesLogSource(navigationProcessLogSources_[i], stoppedNodes))
                navigationProcessLogSources_.removeAt(i);
    }
    if (process.exitStatus() == QProcess::NormalExit && process.exitCode() == 0) {
        appendOperationLog(tr("遠端導航進程名清理完成（namespace=%1）：%2").arg(ns, output));
    } else {
        appendOperationLog(tr("遠端導航進程清理未完整完成（namespace=%1，退出碼=%2）：%3 %4")
            .arg(ns).arg(process.exitCode()).arg(output, error));
    }
}

bool MainWindow::requireRemoteConnection()
{
    if (!remoteMode() || remoteConnected_)
        return true;
    appendOperationLog(tr("请先验证 SSH 连接与远端工作区"));
    return false;
}

void MainWindow::setConnectionEditable(bool editable)
{
    connectionMode_->setEnabled(editable);
    for (auto *edit : {sshHostEdit_, sshUserEdit_, sshPortEdit_, remoteProjectEdit_, remoteDomainEdit_})
        edit->setReadOnly(!editable);
}

void MainWindow::connectRemote()
{
    if (!remoteMode()) {
        remoteStatus_->setText(tr("本机 ROS 模式"));
        return;
    }
    bool portOk = false;
    const int port = sshPortEdit_->text().trimmed().toInt(&portOk);
    if (sshHostEdit_->text().trimmed().isEmpty() || sshUserEdit_->text().trimmed().isEmpty() ||
        !portOk || port < 1 || port > 65535 || !remoteProjectEdit_->text().startsWith('/')) {
        remoteStatus_->setText(tr("请填写主机、用户、有效端口和项目绝对路径"));
        return;
    }
    remoteStatus_->setText(tr("正在验证…"));
    const QString project = shellQuote(remoteProjectEdit_->text().trimmed());
    const QString check = QStringLiteral("cd %1 && test -f install/local_setup.bash && "
        "source /opt/ros/humble/setup.bash && "
        "source install_teb/setup.bash && python3 -c 'import rclpy' && printf READY")
        .arg(project);
    QProcess verify;
    verify.start(QStringLiteral("ssh"), sshArguments(check));
    if (!verify.waitForStarted(3000) || !verify.waitForFinished(10000) ||
        verify.exitCode() != 0 || !verify.readAllStandardOutput().contains("READY")) {
        remoteStatus_->setText(tr("连接失败"));
        appendOperationLog(tr("SSH 验证失败：%1").arg(QString::fromUtf8(verify.readAllStandardError()).trimmed()));
        return;
    }
    QSettings settings(QStringLiteral("outdoor_nav"), QStringLiteral("map_editor"));
    settings.setValue(QStringLiteral("ssh/host"), sshHostEdit_->text().trimmed());
    settings.setValue(QStringLiteral("ssh/user"), sshUserEdit_->text().trimmed());
    settings.setValue(QStringLiteral("ssh/port"), sshPortEdit_->text().trimmed());
    settings.setValue(QStringLiteral("ssh/domain"), remoteDomainEdit_->text().trimmed());
    settings.setValue(QStringLiteral("ssh/project"), remoteProjectEdit_->text().trimmed());
    settings.setValue(QStringLiteral("ssh/mode"), 1);
    resetBackendStatus();
    localizationPoseTimeMs_ = 0;
    localizationFrame_.clear();
    liveMapReceiptTimeMs_ = 0;
    globalCostmap_ = CostmapSnapshot{};
    remoteConnected_ = true;
    remoteStatus_->setText(tr("已连接"));
    appendOperationLog(tr("SSH 已连接，远端项目：%1").arg(remoteProjectEdit_->text().trimmed()));
    if (remoteTelemetry_) {
        // Intentional replacement must not let the old process mark the new
        // connection disconnected from its finished callback.
        remoteTelemetry_->disconnect(this);
        qint64 groupId = remoteTelemetry_->processId();
        stopProcessGroup(remoteTelemetry_, groupId, 1000);
        remoteTelemetry_->deleteLater();
    }
    remoteTelemetry_ = new QProcess(this);
    remoteTelemetryBuffer_.clear();
    connect(remoteTelemetry_, &QProcess::readyReadStandardOutput, this, &MainWindow::readRemoteTelemetry);
    connect(remoteTelemetry_, &QProcess::readyReadStandardError, this, [this] {
        appendOperationLog(QString::fromUtf8(remoteTelemetry_->readAllStandardError()).trimmed());
    });
    connect(remoteTelemetry_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
            [this](int code, QProcess::ExitStatus) {
        remoteConnected_ = false;
        resetBackendStatus();
        remoteStatus_->setText(tr("数据流已断开"));
        appendOperationLog(tr("远端 ROS 数据流退出，代码 %1").arg(code));
    });
    const QString domain = remoteDomainEdit_->text().trimmed().isEmpty() ? QString() :
        QStringLiteral("export ROS_DOMAIN_ID=%1 && ").arg(shellQuote(remoteDomainEdit_->text().trimmed()));
    const QString stream = QStringLiteral("cd %1 && %2 %3 source /opt/ros/humble/setup.bash && "
        "source install_teb/setup.bash && exec python3 -u - --namespace %4")
        .arg(project, domain, remoteDdsEnvironment(), shellQuote(namespaceEdit_->text().trimmed()));
    startInProcessGroup(remoteTelemetry_, QStringLiteral("ssh"), sshArguments(stream));
    QFile script(QStringLiteral(":/remote_telemetry.py"));
    if (!script.open(QIODevice::ReadOnly)) {
        appendOperationLog(tr("无法读取内置远端数据流脚本"));
        remoteConnected_ = false;
        return;
    }
    remoteTelemetry_->write(script.readAll());
    remoteTelemetry_->closeWriteChannel();
}

void MainWindow::readRemoteTelemetry()
{
    remoteTelemetryBuffer_ += remoteTelemetry_->readAllStandardOutput();
    while (true) {
        const int end = remoteTelemetryBuffer_.indexOf('\n');
        if (end < 0)
            break;
        const QByteArray line = remoteTelemetryBuffer_.left(end);
        remoteTelemetryBuffer_.remove(0, end + 1);
        const QJsonDocument doc = QJsonDocument::fromJson(line);
        const QJsonObject object = doc.object();
        const QString kind = object.value(QStringLiteral("kind")).toString();
        if (kind == QLatin1String("backend_status")) {
            if (remoteMode() && remoteConnected_)
                onBackendStatus(object.value(QStringLiteral("status")).toString(),
                    object.value(QStringLiteral("publishers")).toInt(),
                    object.value(QStringLiteral("initialpose_ready")).toBool(),
                    object.value(QStringLiteral("amcl_ready")).toBool(),
                    object.value(QStringLiteral("event")).toBool());
        } else if (kind == QLatin1String("map")) {
            const int width = object.value(QStringLiteral("width")).toInt();
            const int height = object.value(QStringLiteral("height")).toInt();
            const QByteArray data = QByteArray::fromBase64(object.value(QStringLiteral("data")).toString().toLatin1());
            if (width <= 0 || height <= 0 || width > 10000 || height > 10000 ||
                data.size() != static_cast<qsizetype>(width) * height)
                continue;
            QImage image(width, height, QImage::Format_Grayscale8);
            for (int y = 0; y < height; ++y) {
                auto *row = image.scanLine(height - 1 - y);
                for (int x = 0; x < width; ++x) {
                    const int occupancy = static_cast<signed char>(data[y * width + x]);
                    row[x] = occupancy < 0 ? 150 : static_cast<uchar>(255 - qBound(0, occupancy, 100) * 255 / 100);
                }
            }
            onLiveMap(image, object.value(QStringLiteral("resolution")).toDouble(),
                      object.value(QStringLiteral("origin_x")).toDouble(),
                      object.value(QStringLiteral("origin_y")).toDouble(),
                      object.value(QStringLiteral("origin_yaw")).toDouble(),
                      object.value(QStringLiteral("frame")).toString());
        } else if (kind == QLatin1String("costmap")) {
            const int width = object.value(QStringLiteral("width")).toInt();
            const int height = object.value(QStringLiteral("height")).toInt();
            const qint64 count = static_cast<qint64>(width) * height;
            if (width <= 0 || height <= 0 || width > 10000 || height > 10000 ||
                count > 64000000)
                continue;
            const QByteArray data = QByteArray::fromBase64(object.value(QStringLiteral("data")).toString().toLatin1());
            if (data.size() != count)
                continue;
            onGlobalCostmap(width, height, object.value(QStringLiteral("resolution")).toDouble(),
                            object.value(QStringLiteral("origin_x")).toDouble(),
                            object.value(QStringLiteral("origin_y")).toDouble(),
                            object.value(QStringLiteral("origin_yaw")).toDouble(), data,
                            object.value(QStringLiteral("frame")).toString());
        } else if (kind == QLatin1String("pose")) {
            onLivePose(object.value(QStringLiteral("x")).toDouble(), object.value(QStringLiteral("y")).toDouble(),
                       object.value(QStringLiteral("yaw")).toDouble(), object.value(QStringLiteral("frame")).toString());
        } else if (kind == QLatin1String("tf_pose")) {
            onLocalizationPose(object.value(QStringLiteral("x")).toDouble(),
                               object.value(QStringLiteral("y")).toDouble(),
                               object.value(QStringLiteral("yaw")).toDouble(),
                               object.value(QStringLiteral("frame")).toString());
        } else if (kind == QLatin1String("log")) {
            appendLog(object.value(QStringLiteral("node")).toString(), object.value(QStringLiteral("level")).toInt(),
                      object.value(QStringLiteral("message")).toString());
        }
    }
    if (remoteTelemetryBuffer_.size() > 100000000)
        remoteTelemetryBuffer_.clear();
}

QString MainWindow::selectedMode() const
{
    switch (modeTabs_->currentIndex()) {
    case 1: return QStringLiteral("lidar_mapping");
    case 2: return QStringLiteral("network_nav");
    default: return QStringLiteral("gps_navigation");
    }
}

void MainWindow::logProcess(QProcess *process, const QString &name)
{
    const auto output = QString::fromUtf8(process->readAllStandardOutput())
                      + QString::fromUtf8(process->readAllStandardError());
    static const QRegularExpression rosLine(
        QStringLiteral(R"(\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s+\[[^\]]+\]\s+\[([^\]]+)\])"));
    for (const QString &line : output.split('\n')) {
        if (line.trimmed().isEmpty())
            continue;
        const auto match = rosLine.match(line);
        if (process == navProcess_ && match.hasMatch() &&
            !navigationProcessLogSources_.contains(match.captured(2)))
            navigationProcessLogSources_.append(match.captured(2));
        const QString levelText = match.hasMatch() ? match.captured(1) : QString();
        const int level = levelText == QLatin1String("FATAL") || levelText == QLatin1String("ERROR") ||
                line.contains(QLatin1String("[ERROR]")) ? 40
            : levelText == QLatin1String("WARN") || levelText == QLatin1String("WARNING") ||
                line.contains(QLatin1String("[WARN]")) ? 30
            : levelText == QLatin1String("DEBUG") ? 10 : 20;
        appendLog(match.hasMatch() ? match.captured(2) : name, level, line.trimmed());
    }
}

void MainWindow::startMode()
{
    if (!requireRemoteConnection())
        return;
    const QString mode = selectedMode();
    if (canvasTabs_)
        canvasTabs_->setCurrentIndex(mode == QStringLiteral("lidar_mapping") ? 0 : 1);
    if (navProcess_ && navProcess_->state() != QProcess::NotRunning) {
        if (activeMode_ == mode) {
            appendOperationLog(tr("导航组件已在运行：%1").arg(mode));
            return;
        }
        appendOperationLog(tr("请先停止当前模式 %1，再启动 %2").arg(activeMode_, mode));
        pendingTaskArgs_.clear();
        return;
    }
    const QString ns = namespaceEdit_->text().trimmed();
    // Physical drivers belong to the independent hardware boot service.
    // Keeping them outside this launch also keeps stopMode's process-group
    // cleanup from terminating the Go2-W, MID360 and MAVROS drivers.
    QStringList args{QStringLiteral("launch"), QStringLiteral("robot_launch"),
                     QStringLiteral("real.launch.py"), QStringLiteral("nav_mode:=") + mode,
                     QStringLiteral("robot_namespace:=") + ns,
                     QStringLiteral("use_sim_time:=") + (rosBridge_->simulationMode() ? QStringLiteral("true") : QStringLiteral("false")),
                     QStringLiteral("use_go2w_driver:=false"),
                     QStringLiteral("use_mid360:=false"),
                     QStringLiteral("use_foxglove:=false")};
    if (!rosBridge_->navigationParamsFile().trimmed().isEmpty())
        args << QStringLiteral("params_file:=") + rosBridge_->navigationParamsFile().trimmed();
    // MAVROS belongs to hardware startup; real GPS navigation sets PX4 origin.
    if (mode == QStringLiteral("gps_navigation")) {
        args << QStringLiteral("use_mavros:=false")
             << (rosBridge_->simulationMode() ? QStringLiteral("use_auto_origin:=false")
                                              : QStringLiteral("use_auto_origin:=true"));
    }
    if (mode == QStringLiteral("lidar_mapping")) {
        if (mapOutputEdit_->text().trimmed().isEmpty()) {
            appendOperationLog(tr("雷达建图需要地图输出目录"));
            return;
        }
        const QString outputPath = navigationPath(mapOutputEdit_->text());
        if (outputPath.isEmpty())
            return;
        args << QStringLiteral("map_output_dir:=") + outputPath;
        args << QStringLiteral("enable_area_search:=") +
            (mappingAreaSearchCheck_->isChecked() ? QStringLiteral("true") : QStringLiteral("false"));
        args << QStringLiteral("pcd_only:=true");
        if (!oldPcdEdit_->text().trimmed().isEmpty()) {
            const QString oldPcdPath = navigationPath(oldPcdEdit_->text());
            if (oldPcdPath.isEmpty())
                return;
            args << QStringLiteral("map_path:=") + oldPcdPath;
        }
    } else if (mode == QStringLiteral("network_nav")) {
        const QString directory = mapDirectoryEdit_->text().trimmed();
        if (directory.isEmpty()) {
            appendOperationLog(tr("室内地图导航需要地图目录"));
            return;
        }
        const QString remoteDirectory = navigationPath(directory);
        if (remoteDirectory.isEmpty())
            return;
        args << QStringLiteral("map_directory:=") + remoteDirectory
             << QStringLiteral("map_source:=") + mapSourceCombo_->currentText();
        if (!pcdPathEdit_->text().trimmed().isEmpty()) {
            const QString pcdPath = navigationPath(pcdPathEdit_->text());
            if (pcdPath.isEmpty())
                return;
            args << QStringLiteral("map_path:=") + pcdPath;
        }
        if (!tomogramPathEdit_->text().trimmed().isEmpty()) {
            const QString tomogramPath = navigationPath(tomogramPathEdit_->text());
            if (tomogramPath.isEmpty())
                return;
            args << QStringLiteral("tomogram_path:=") + tomogramPath;
        }
    }
    if (!navProcess_) {
        navProcess_ = new QProcess(this);
        connect(navProcess_, &QProcess::readyReadStandardOutput, this,
                [this] { logProcess(navProcess_, tr("导航")); });
        connect(navProcess_, &QProcess::readyReadStandardError, this,
                [this] { logProcess(navProcess_, tr("导航")); });
        connect(navProcess_, &QProcess::started, this, [this] {
            navProcessGroupId_ = navProcess_->processId();
            appendOperationLog(tr("导航启动进程已创建；等待 ROS Action 服务就绪"));
            if (!pendingTaskArgs_.isEmpty())
                QTimer::singleShot(1000, this, &MainWindow::launchTask);
        });
        connect(navProcess_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) {
            appendOperationLog(tr("导航启动进程错误：%1").arg(navProcess_->errorString()));
            pendingTaskArgs_.clear();
            activeMode_.clear();
            setConnectionEditable(true);
        });
        connect(navProcess_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
                this, [this](int code, QProcess::ExitStatus) {
            stopProcessGroup(navProcess_, navProcessGroupId_, 1500);
            stopLocalRviz();
            logProcess(navProcess_, tr("导航"));
            appendOperationLog(tr("导航启动进程退出，代码 %1").arg(code));
            activeMode_.clear();
            pendingTaskArgs_.clear();
            setConnectionEditable(true);
        });
    }
    activeMode_ = mode;
    navigationProcessLogSources_.clear();
    stoppedLogSources_.clear();
    setConnectionEditable(false);
    appendOperationLog(rosBridge_->simulationMode()
        ? tr("启动仿真导航 %1；传感器与运动由仿真环境提供").arg(mode)
        : tr("启动 %1；真机驱动由 launch_real.sh 单独管理").arg(mode));
    startRosProcess(navProcess_, args);
    startLocalRviz();
}

void MainWindow::startLocalRviz()
{
    if (rvizProcess_ && rvizProcess_->state() != QProcess::NotRunning)
        return;

    QString namespaceName = namespaceEdit_->text().trimmed();
    while (namespaceName.startsWith(QLatin1Char('/'))) namespaceName.remove(0, 1);
    while (namespaceName.endsWith(QLatin1Char('/'))) namespaceName.chop(1);
    if (namespaceName.isEmpty()) {
        appendOperationLog(tr("机器人 namespace 为空，未启动本机 RViz"));
        return;
    }

    QFile resource(QStringLiteral(":/navigation.rviz"));
    if (!resource.open(QIODevice::ReadOnly)) {
        appendOperationLog(tr("读取本機 RViz 配置失败：%1").arg(resource.errorString()));
        return;
    }
    QByteArray config = resource.readAll();
    config.replace("@ROBOT_NS@", namespaceName.toUtf8());

    rvizConfigFile_ = new QTemporaryFile(QDir::tempPath() + QStringLiteral("/map_editor_rviz_XXXXXX.rviz"), this);
    rvizConfigFile_->setAutoRemove(true);
    if (!rvizConfigFile_->open() || rvizConfigFile_->write(config) != config.size()) {
        appendOperationLog(tr("建立本機 RViz 配置失敗：%1").arg(rvizConfigFile_->errorString()));
        delete rvizConfigFile_;
        rvizConfigFile_ = nullptr;
        return;
    }
    rvizConfigFile_->close();

    if (!rvizProcess_) {
        rvizProcess_ = new QProcess(this);
        connect(rvizProcess_, &QProcess::started, this, [this] {
            rvizProcessGroupId_ = rvizProcess_->processId();
            appendOperationLog(tr("本機 RViz 已啟動；等待本機 DDS 發現導航 topic"));
        });
        connect(rvizProcess_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) {
            appendOperationLog(tr("本機 RViz 啟動失敗：%1").arg(rvizProcess_->errorString()));
        });
        connect(rvizProcess_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
                this, [this](int code, QProcess::ExitStatus) {
            rvizProcessGroupId_ = 0;
            appendOperationLog(tr("本機 RViz 已退出，代碼 %1").arg(code));
        });
    }
    startInProcessGroup(rvizProcess_, QStringLiteral("rviz2"),
                        {QStringLiteral("-d"), rvizConfigFile_->fileName()});
}

void MainWindow::stopLocalRviz()
{
    if (rvizProcess_ && (rvizProcess_->state() != QProcess::NotRunning || rvizProcessGroupId_ > 0))
        stopProcessGroup(rvizProcess_, rvizProcessGroupId_, 2000);
    if (rvizConfigFile_) {
        delete rvizConfigFile_;
        rvizConfigFile_ = nullptr;
    }
}

void MainWindow::launchTask()
{
    if (pendingTaskArgs_.isEmpty() || !navProcess_ ||
        navProcess_->state() != QProcess::Running)
        return;
    if (!taskProcess_) {
        taskProcess_ = new QProcess(this);
        connect(taskProcess_, &QProcess::readyReadStandardOutput, this,
                [this] { logProcess(taskProcess_, tr("任务")); });
        connect(taskProcess_, &QProcess::readyReadStandardError, this,
                [this] { logProcess(taskProcess_, tr("任务")); });
        connect(taskProcess_, &QProcess::started, this, [this] {
            taskProcessGroupId_ = taskProcess_->processId();
        });
        connect(taskProcess_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) {
            appendOperationLog(tr("任务命令错误：%1").arg(taskProcess_->errorString()));
        });
        connect(taskProcess_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
                this, [this](int code, QProcess::ExitStatus) {
            stopProcessGroup(taskProcess_, taskProcessGroupId_, 1000);
            logProcess(taskProcess_, tr("任务"));
            appendOperationLog(tr("任务命令退出，代码 %1").arg(code));
            if (mappingSaveOnTaskFinish_ && activeMode_ == QStringLiteral("lidar_mapping")) {
                mappingSaveOnTaskFinish_ = false;
                appendOperationLog(tr("区域搜索任务结束，自动保存 PCD 地图"));
                saveMappingResults();
            }
        });
    }
    if (taskProcess_->state() != QProcess::NotRunning) {
        appendOperationLog(tr("上一条任务仍在运行，请等待其终态"));
        pendingTaskArgs_.clear();
        return;
    }
    appendOperationLog(tr("发送 ROS 任务：%1").arg(pendingTaskArgs_.mid(0, 3).join(' ')));
    mappingSaveOnTaskFinish_ = activeMode_ == QStringLiteral("lidar_mapping");
    startRosProcess(taskProcess_, pendingTaskArgs_);
    pendingTaskArgs_.clear();
}

void MainWindow::submitTask()
{
    if (taskProcess_ && taskProcess_->state() != QProcess::NotRunning) {
        appendOperationLog(tr("已有任务命令正在等待反馈"));
        return;
    }
    const QString ns = namespaceEdit_->text().trimmed();
    const QString mode = selectedMode();
    if (mode == QStringLiteral("lidar_mapping")) {
        if (!mappingAreaSearchCheck_->isChecked()) {
            appendOperationLog(tr("当前为手动遥控建图；请使用遥控操作，结束时点击“停止导航”保存 PCD"));
            return;
        }
        const QString id = QUuid::createUuid().toString(QUuid::WithoutBraces);
        const QString goal = QStringLiteral(
            "{task_id: '%1', area: {coordinate_mode: 1, center_enu: {x: %2, y: %3, z: 0.0}, length_m: %4, width_m: %5, yaw_deg: 0.0}}")
            .arg(id).arg(mappingX_->value(), 0, 'g', 16).arg(mappingY_->value(), 0, 'g', 16)
            .arg(mappingLength_->value(), 0, 'g', 16).arg(mappingWidth_->value(), 0, 'g', 16);
        pendingTaskArgs_ = QStringList{QStringLiteral("action"), QStringLiteral("send_goal"),
                            QStringLiteral("/") + ns + QStringLiteral("/area_search"),
                            QStringLiteral("task_interfaces/action/AreaSearch"), goal};
    } else {
        const double x = mode == QStringLiteral("network_nav") ? networkX_->value() : gpsX_->value();
        const double y = mode == QStringLiteral("network_nav") ? networkY_->value() : gpsY_->value();
        const double z = mode == QStringLiteral("network_nav") ? networkZ_->value() : 0.0;
        const QString goal = QStringLiteral(
            "{pose: {header: {frame_id: '%1/map'}, pose: {position: {x: %2, y: %3, z: %4}, orientation: {w: 1.0}}}}")
            .arg(ns).arg(x, 0, 'g', 16).arg(y, 0, 'g', 16).arg(z, 0, 'g', 16);
        pendingTaskArgs_ = QStringList{QStringLiteral("action"), QStringLiteral("send_goal"),
                            QStringLiteral("/") + ns + QStringLiteral("/navigate_to_pose"),
                            QStringLiteral("nav2_msgs/action/NavigateToPose"), goal,
                            QStringLiteral("--feedback")};
    }
    if (navProcess_ && navProcess_->state() == QProcess::Running && activeMode_ == mode)
        launchTask();
    else
        startMode();
}

bool MainWindow::runRosCommand(const QStringList &args, QByteArray *standardOutput,
                              QByteArray *standardError, int timeoutMs) const
{
    QProcess process;
    if (remoteMode()) {
        if (!remoteConnected_) {
            if (standardError) *standardError = tr("SSH 远端尚未连接").toUtf8();
            return false;
        }
        process.start(QStringLiteral("ssh"), sshArguments(remoteRosCommand(args)));
    } else {
        process.start(QStringLiteral("ros2"), args);
    }
    if (!process.waitForStarted(2500)) {
        if (standardError) *standardError = process.errorString().toUtf8();
        return false;
    }
    if (!process.waitForFinished(timeoutMs)) {
        process.kill();
        process.waitForFinished(1000);
        if (standardOutput) *standardOutput = process.readAllStandardOutput();
        if (standardError) *standardError = process.readAllStandardError() + "\ncommand timed out";
        return false;
    }
    if (standardOutput) *standardOutput = process.readAllStandardOutput();
    if (standardError) *standardError = process.readAllStandardError();
    return process.exitStatus() == QProcess::NormalExit && process.exitCode() == 0;
}

bool MainWindow::validateNavigationGoal(QString *reason)
{
    if (!view_ || !view_->hasMapData()) {
        if (reason) *reason = tr("尚未加载 PCD、栅格地图或实时地图");
        return false;
    }
    if (!navigationGoalSelected_) {
        if (reason) *reason = tr("请先在地图上选择目标点");
        return false;
    }
    if (selectedMode() != QLatin1String("network_nav")) {
        if (reason) *reason = tr("请切换到室内地图导航模式后发送 map 目标");
        return false;
    }
    const QString mapFrame = currentMapFrame();
    auto hasFreshLocalization = [&] {
        return navigationLocalizationFresh(localizationFrame_, mapFrame, localizationPoseTimeMs_,
                                           QDateTime::currentMSecsSinceEpoch());
    };
    if (!hasFreshLocalization()) {
        constexpr int waitTimeoutMs = 15000;
        QDialog dialog(this);
        dialog.setWindowTitle(tr("等待定位 TF"));
        auto *layout = new QVBoxLayout(&dialog);
        auto *label = new QLabel(tr("正在等待 %1 → base_link 的定位 TF，最多等待 15 秒…").arg(mapFrame));
        label->setWordWrap(true);
        layout->addWidget(label);
        auto *buttons = new QDialogButtonBox(QDialogButtonBox::Cancel);
        layout->addWidget(buttons);
        connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        QTimer poll;
        QTimer timeout;
        timeout.setSingleShot(true);
        bool timedOut = false;
        connect(&poll, &QTimer::timeout, &dialog, [&] {
            if (hasFreshLocalization())
                dialog.accept();
        });
        connect(&timeout, &QTimer::timeout, &dialog, [&] {
            timedOut = true;
            dialog.reject();
        });
        navigationGoalStatus_->setText(tr("等待定位 TF（最多 15 秒，目標尚未發送）"));
        appendOperationLog(tr("等待新鮮定位 TF，最長 15 秒：%1").arg(mapFrame));
        poll.start(100);
        timeout.start(waitTimeoutMs);
        // Keep processing telemetry/ROS signals while waiting; never block the
        // callbacks that deliver the TF being awaited.
        const bool accepted = dialog.exec() == QDialog::Accepted;
        poll.stop();
        timeout.stop();
        if (!accepted || !hasFreshLocalization()) {
            if (reason) *reason = timedOut
                ? tr("等待 15 秒後仍沒有新鮮定位 TF（地圖 frame=%1）；請檢查定位及 TF 通訊").arg(mapFrame)
                : tr("已取消等待定位 TF");
            return false;
        }
    }
    const QString ns = namespaceEdit_->text().trimmed();
    const QString actionPrefix = ns.isEmpty() ? QString() : QStringLiteral("/") + ns;
    const QStringList requiredActions{
        actionPrefix + QStringLiteral("/navigate_to_pose"),
        actionPrefix + QStringLiteral("/compute_path_to_pose"),
        actionPrefix + QStringLiteral("/follow_path")};
    for (const QString &action : requiredActions) {
        QByteArray output, error;
        if (!runRosCommand({QStringLiteral("action"), QStringLiteral("info"), action}, &output, &error)) {
            if (reason) *reason = tr("无法查询导航 Action %1：%2")
                .arg(action, QString::fromUtf8(error).trimmed());
            return false;
        }
        if (!navigationActionHasServer(QString::fromUtf8(output))) {
            if (reason) *reason = tr("导航 Action 服务未就绪：%1").arg(action);
            return false;
        }
    }

    QString expectedMapPath;
    QString nodeName;
    QString parameterName;
    const QString requestedSource = mapSourceCombo_->currentText();
    QString pcdPath = pcdPathEdit_->text().trimmed();
    if (pcdPath.isEmpty()) {
        const QDir directory(mapDirectoryEdit_->text().trimmed());
        for (const QString &candidate : {QStringLiteral("optimized_map.pcd"), QStringLiteral("map.pcd")}) {
            const QString fullPath = directory.filePath(candidate);
            if (QFileInfo(fullPath).isFile()) {
                pcdPath = fullPath;
                break;
            }
        }
    }
    const bool activePcdMode = requestedSource == QLatin1String("pcd") ||
        (requestedSource == QLatin1String("auto") && !pcdPath.isEmpty());
    const QString cleanNs = ns.isEmpty() ? QString() : QStringLiteral("/") + ns;
    if (activePcdMode) {
        expectedMapPath = navigationPath(pcdPath);
        nodeName = cleanNs + QStringLiteral("/lio_backend");
        parameterName = QStringLiteral("map_path");
    } else {
        expectedMapPath = navigationPath(QDir(mapDirectoryEdit_->text().trimmed())
                                             .filePath(QStringLiteral("map.yaml")));
        nodeName = cleanNs + QStringLiteral("/map_server");
        parameterName = QStringLiteral("yaml_filename");
    }
    if (expectedMapPath.trimmed().isEmpty()) {
        if (reason) *reason = tr("无法确定当前导航模式加载的地图文件");
        return false;
    }
    QByteArray pathOutput, pathError;
    if (!runRosCommand({QStringLiteral("param"), QStringLiteral("get"), QStringLiteral("--no-daemon"),
                        nodeName, parameterName}, &pathOutput, &pathError, 10000)) {
        if (reason) *reason = tr("无法读取当前导航地图参数 %1.%2：%3")
            .arg(nodeName, parameterName, QString::fromUtf8(pathError).trimmed());
        return false;
    }
    const QString actualMapPath = QString::fromUtf8(pathOutput).trimmed();
    const QString valuePrefix = QStringLiteral("String value is:");
    const QString actualValue = actualMapPath.startsWith(valuePrefix)
        ? actualMapPath.mid(valuePrefix.size()).trimmed() : actualMapPath;
    if (QDir::cleanPath(actualValue) != QDir::cleanPath(expectedMapPath)) {
        if (reason) *reason = tr("导航节点加载的地图与编辑器不一致：导航=%1，编辑器=%2")
            .arg(actualValue, expectedMapPath);
        return false;
    }

    // The editor is a task submission client, not a second planner.
    // An available, current global costmap may veto a definite hard collision
    // or out-of-map goal. Unknown and soft costs are interpreted by NavFn;
    // stale/missing previews and static/live display grids are not admission gates.
    const double x = networkX_->value(), y = networkY_->value();
    if (!std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(networkZ_->value()) || !std::isfinite(networkYaw_->value())) {
        if (reason) *reason = tr("目标坐标或朝向无效");
        return false;
    }
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    const bool costmapFresh = globalCostmap_.receiptTimeMs > 0 &&
        now >= globalCostmap_.receiptTimeMs && now - globalCostmap_.receiptTimeMs <= 2500;
    if (costmapFresh) {
        if (globalCostmap_.frame != mapFrame) {
            if (reason) *reason = tr("全局代价地图 frame 不匹配：收到 %1，期望 %2")
                .arg(globalCostmap_.frame, mapFrame);
            return false;
        }
        const NavigationCellState state = checkNavigationOccupancyCell(globalCostmap_.data,
            globalCostmap_.width, globalCostmap_.height, globalCostmap_.resolution,
            globalCostmap_.originX, globalCostmap_.originY, globalCostmap_.originYaw, x, y);
        if (!navigationGoalCellMaySubmit(state)) {
            if (reason) {
                switch (state) {
                case NavigationCellState::Outside:
                    *reason = tr("目标超出当前全局代价地图范围"); break;
                case NavigationCellState::Occupied:
                    *reason = tr("目标位于内切碰撞区或致命障碍"); break;
                default:
                    *reason = tr("全局代价地图数据无效"); break;
                }
            }
            return false;
        }
    }
    return true;
}

void MainWindow::sendNavigationGoal()
{
    if (remoteMode() && !requireRemoteConnection())
        return;
    if (navigationGoalSubmitting_)
        return;
    QScopedValueRollback<bool> submitting(navigationGoalSubmitting_, true);
    // Do not send a second request while the first is still awaiting admission.
    // Once accepted, NetNavigator owns preemption and cancels its previous goal.
    if (navigationGoalProcess_ && navigationGoalProcess_->state() != QProcess::NotRunning &&
        !navigationGoalAccepted_) {
        navigationGoalStatus_->setText(tr("上一目标尚未收到接受确认，请稍后重试"));
        return;
    }
    QString reason;
    if (!validateNavigationGoal(&reason)) {
        navigationGoalStatus_->setText(tr("未发送：%1").arg(reason));
        appendOperationLog(tr("导航目标被前置检查阻止：%1").arg(reason));
        return;
    }

    const QString frame = currentMapFrame();
    const QString ns = namespaceEdit_->text().trimmed();
    const QString endpoint = navigationGoalActionEndpoint(ns);
    const double yaw = networkYaw_->value() * 3.14159265358979323846 / 180.0;
    const QString goal = navigationGoalActionPayload(frame, networkX_->value(), networkY_->value(),
                                                      networkZ_->value(), yaw);
    const QStringList args{QStringLiteral("action"), QStringLiteral("send_goal"), endpoint,
                           QStringLiteral("nav2_msgs/action/NavigateToPose"), goal,
                           QStringLiteral("--feedback")};
    // Keep older CLI clients alive until the server reports their terminal
    // result. Killing a CLI/SSH process is not a ROS Action cancellation.
    // Only the newest request may update the target status widget.
    auto *process = new QProcess(this);
    navigationGoalProcess_ = process;
    navigationGoalProcesses_.append(process);
    connect(process, &QProcess::readyReadStandardOutput, this,
            [this, process] { readNavigationGoalProcess(process); });
    connect(process, &QProcess::readyReadStandardError, this,
            [this, process] { readNavigationGoalProcess(process); });
    connect(process, &QProcess::started, this, [this, process] {
        if (navigationGoalProcess_ == process)
            navigationGoalStatus_->setText(tr("目标命令已启动，等待 Nav2 接受"));
    });
    connect(process, &QProcess::errorOccurred, this, [this, process](QProcess::ProcessError error) {
        if (navigationGoalProcess_ == process)
            navigationGoalStatus_->setText(tr("目标命令错误：%1；若旧目标未被抢占，可能仍在执行")
                .arg(process->errorString()));
        appendOperationLog(tr("导航目标命令错误：%1").arg(process->errorString()));
        if (error == QProcess::FailedToStart) {
            if (navigationGoalProcess_ == process) navigationGoalProcess_ = nullptr;
            navigationGoalProcesses_.removeAll(process);
            process->deleteLater();
        }
    });
    connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
            this, [this, process](int code, QProcess::ExitStatus) {
        readNavigationGoalProcess(process);
        if (navigationGoalProcess_ == process) {
            if (navigationGoalOutput_.contains(QStringLiteral("Goal rejected"), Qt::CaseInsensitive))
                navigationGoalStatus_->setText(tr("Nav2 拒绝目标；此前任务可能仍在执行"));
            else if (code == 0 && navigationGoalOutput_.contains(QStringLiteral("SUCCEEDED"), Qt::CaseInsensitive))
                navigationGoalStatus_->setText(tr("导航 Action 报告 SUCCEEDED"));
            else if (navigationGoalOutput_.contains(QStringLiteral("ABORTED"), Qt::CaseInsensitive))
                navigationGoalStatus_->setText(tr("导航后端报告 ABORTED，请查看规划/控制日志"));
            else if (navigationGoalOutput_.contains(QStringLiteral("CANCELED"), Qt::CaseInsensitive))
                navigationGoalStatus_->setText(tr("导航后端报告 CANCELED"));
            else
                navigationGoalStatus_->setText(tr("导航命令结束（代码 %1），请查看 Action 结果").arg(code));
            navigationGoalProcess_ = nullptr;
        }
        appendOperationLog(tr("NavigateToPose 命令结束，退出码 %1").arg(code));
        navigationGoalProcesses_.removeAll(process);
        process->deleteLater();
    });
    navigationGoalOutput_.clear();
    navigationGoalAccepted_ = false;
    navigationGoalStatus_->setText(tr("正在发送到 %1，目标 (%2, %3, %4) yaw=%5°")
        .arg(endpoint).arg(networkX_->value(), 0, 'f', 3).arg(networkY_->value(), 0, 'f', 3)
        .arg(networkZ_->value(), 0, 'f', 3).arg(networkYaw_->value(), 0, 'f', 2));
    appendOperationLog(tr("发送 NavigateToPose：%1 frame=%2 x=%3 y=%4 z=%5 yaw=%6°")
        .arg(endpoint, frame).arg(networkX_->value(), 0, 'f', 8).arg(networkY_->value(), 0, 'f', 8)
        .arg(networkZ_->value(), 0, 'f', 8).arg(networkYaw_->value(), 0, 'f', 6));
    startRosProcess(process, args);
}

void MainWindow::readNavigationGoalProcess(QProcess *process)
{
    if (!process)
        return;
    const QString output = QString::fromUtf8(process->readAllStandardOutput()) +
                          QString::fromUtf8(process->readAllStandardError());
    if (output.isEmpty())
        return;
    if (navigationGoalProcess_ == process) {
        navigationGoalOutput_ += output;
        if (!navigationGoalAccepted_ &&
            navigationGoalOutput_.contains(QStringLiteral("Goal accepted"), Qt::CaseInsensitive)) {
            navigationGoalAccepted_ = true;
            navigationGoalStatus_->setText(tr("Nav2 已接受目标，导航执行中（可提交新目标）"));
        }
        if (navigationGoalOutput_.size() > 100000)
            navigationGoalOutput_.remove(0, navigationGoalOutput_.size() - 100000);
    }
    const QStringList lines = output.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
    for (const QString &line : lines) {
        appendLog(tr("NavigateToPose"), line.contains(QStringLiteral("reject"), Qt::CaseInsensitive) ? 30 : 20,
                  line.trimmed());
        if (navigationGoalProcess_ != process)
            continue;
        if (line.contains(QStringLiteral("Goal rejected"), Qt::CaseInsensitive))
            navigationGoalStatus_->setText(tr("Nav2 拒绝目标；此前任务可能仍在执行"));
        // Acceptance is latched from accumulated output above, including
        // messages split across reads, and survives feedback log truncation.
    }
}

void MainWindow::saveMappingResults()
{
    if (!requireRemoteConnection())
        return;
    if (!navProcess_ || navProcess_->state() != QProcess::Running ||
        activeMode_ != QStringLiteral("lidar_mapping")) {
        appendOperationLog(tr("请先启动雷达建图模式"));
        return;
    }
    if (!saveProcess_) {
        saveProcess_ = new QProcess(this);
        connect(saveProcess_, &QProcess::readyReadStandardOutput, this,
                [this] {
            saveOutputBuffer_ += QString::fromUtf8(saveProcess_->readAllStandardOutput());
            logProcess(saveProcess_, tr("地图保存"));
        });
        connect(saveProcess_, &QProcess::readyReadStandardError, this,
                [this] {
            saveOutputBuffer_ += QString::fromUtf8(saveProcess_->readAllStandardError());
            logProcess(saveProcess_, tr("地图保存"));
        });
        connect(saveProcess_, &QProcess::started, this, [this] {
            saveProcessGroupId_ = saveProcess_->processId();
        });
        connect(saveProcess_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) {
            appendOperationLog(tr("地图保存命令错误：%1").arg(saveProcess_->errorString()));
        });
        connect(saveProcess_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
                this, [this](int code, QProcess::ExitStatus) {
            stopProcessGroup(saveProcess_, saveProcessGroupId_, 1000);
            saveOutputBuffer_ += QString::fromUtf8(saveProcess_->readAllStandardOutput());
            saveOutputBuffer_ += QString::fromUtf8(saveProcess_->readAllStandardError());
            const bool saved = code == 0 && QRegularExpression(
                QStringLiteral("success\\s*(?::|=)\\s*true"), QRegularExpression::CaseInsensitiveOption)
                .match(saveOutputBuffer_).hasMatch();
            logProcess(saveProcess_, tr("地图保存"));
            appendOperationLog(tr("地图保存命令退出，代码 %1；服务结果：%2")
                .arg(code).arg(saved ? tr("成功") : tr("失败")));
            if (stopAfterMappingSave_) {
                stopAfterMappingSave_ = false;
                if (saved)
                    stopModeNow();
                else
                    appendOperationLog(tr("PCD 保存失败，建图节点保持运行；修复问题后可再次结束并保存"));
            }
        });
    }
    if (saveProcess_->state() != QProcess::NotRunning) {
        appendOperationLog(tr("地图保存仍在进行"));
        return;
    }
    appendOperationLog(tr("请求保存优化 PCD"));
    saveOutputBuffer_.clear();
    startRosProcess(saveProcess_, QStringList{
        QStringLiteral("service"), QStringLiteral("call"),
        QStringLiteral("/") + namespaceEdit_->text().trimmed() +
            QStringLiteral("/optimize_and_save_map"),
        QStringLiteral("std_srvs/srv/Trigger"), QStringLiteral("{}")});
}

void MainWindow::stopMode()
{
    if (activeMode_ == QStringLiteral("lidar_mapping") && navProcess_ &&
        navProcess_->state() == QProcess::Running) {
        if (stopAfterMappingSave_) {
            appendOperationLog(tr("正在等待本轮 PCD 保存完成"));
            return;
        }
        pendingTaskArgs_.clear();
        mappingSaveOnTaskFinish_ = false;
        if (taskProcess_ && taskProcess_->state() == QProcess::Running) {
            QProcess cancel;
            startRosProcess(&cancel, {QStringLiteral("service"), QStringLiteral("call"),
                QStringLiteral("/") + namespaceEdit_->text().trimmed() + QStringLiteral("/area_search/_action/cancel_goal"),
                QStringLiteral("action_msgs/srv/CancelGoal"), QStringLiteral("{}")});
            cancel.waitForStarted(1000);
            qint64 cancelGroupId = cancel.processId();
            if (cancel.waitForFinished(2000))
                appendOperationLog(tr("区域搜索取消请求：%1").arg(QString::fromUtf8(cancel.readAllStandardOutput()).trimmed()));
            stopProcessGroup(&cancel, cancelGroupId, 500);
            stopProcessGroup(taskProcess_, taskProcessGroupId_, 1000);
        }
        stopAfterMappingSave_ = true;
        saveMappingResults();
        return;
    }
    stopModeNow();
}

void MainWindow::stopModeNow()
{
    pendingTaskArgs_.clear();
    stopLocalRviz();
    if (navProcess_ && (navProcess_->state() == QProcess::Running || navProcessGroupId_ > 0) &&
        !activeMode_.isEmpty()) {
        const QString action = activeMode_ == QStringLiteral("lidar_mapping")
            ? QStringLiteral("area_search") : QStringLiteral("navigate_to_pose");
        QProcess cancel;
        startRosProcess(&cancel, {
            QStringLiteral("service"), QStringLiteral("call"),
            QStringLiteral("/") + namespaceEdit_->text().trimmed() +
                QStringLiteral("/") + action + QStringLiteral("/_action/cancel_goal"),
            QStringLiteral("action_msgs/srv/CancelGoal"), QStringLiteral("{}")});
        cancel.waitForStarted(1000);
        qint64 cancelGroupId = cancel.processId();
        if (cancel.waitForFinished(2000)) {
            appendOperationLog(tr("任务取消请求：%1").arg(QString::fromUtf8(cancel.readAllStandardOutput()).trimmed()));
            stopProcessGroup(&cancel, cancelGroupId, 500);
        } else {
            stopProcessGroup(&cancel, cancelGroupId, 500);
        }
    }
    if (taskProcess_ && (taskProcess_->state() != QProcess::NotRunning || taskProcessGroupId_ > 0)) {
        appendOperationLog(tr("停止编辑器启动的任务进程"));
        stopProcessGroup(taskProcess_, taskProcessGroupId_, 1500);
    }
    if (navProcess_ && (navProcess_->state() != QProcess::NotRunning || navProcessGroupId_ > 0)) {
        appendOperationLog(tr("停止编辑器启动的导航/建图节点；外部仿真保持运行"));
        stopProcessGroup(navProcess_, navProcessGroupId_, 5000);
    }
    if (remoteMode()) {
        stopRemoteNavigationProcesses();
    } else {
        removeLogsForStoppedNodes(navigationProcessLogSources_);
        navigationProcessLogSources_.clear();
    }
    activeMode_.clear();
    if (connectionMode_)
        setConnectionEditable(true);
}

void MainWindow::onGpsGoalRequested(double latitude, double longitude, double altitude)
{
    modeTabs_->setCurrentIndex(0);
    const QString ns = namespaceEdit_->text().trimmed();
    const QString goal = QStringLiteral(
        "{header: {frame_id: gps}, latitude: %1, longitude: %2, altitude: %3}")
        .arg(latitude, 0, 'g', 16).arg(longitude, 0, 'g', 16).arg(altitude, 0, 'g', 16);
    pendingTaskArgs_ = QStringList{QStringLiteral("topic"), QStringLiteral("pub"), QStringLiteral("--once"),
                        QStringLiteral("/") + ns + QStringLiteral("/gp_goal"),
                        QStringLiteral("sensor_msgs/msg/NavSatFix"), goal};
    if (navProcess_ && navProcess_->state() == QProcess::Running &&
        activeMode_ == QStringLiteral("gps_navigation"))
        launchTask();
    else
        startMode();
}
