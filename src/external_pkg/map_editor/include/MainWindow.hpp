/**
******************************************************************************
*
* @file       MainWindow.hpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      地图编辑器主窗口：菜单、侧栏工具、地图配置、栅格文件操作与操作日志。
*
*****************************************************************************/

#pragma once

#include <QMainWindow>
#include <QByteArray>
#include <QString>
#include <QStringList>
#include <QVector>
#include <QElapsedTimer>

class MapEditorView;
class QLabel;
class QButtonGroup;
class QAction;
class QCheckBox;
class QGroupBox;
class QRadioButton;
class QDoubleSpinBox;
class QLineEdit;
class QPlainTextEdit;
class QSlider;
class QWidget;
class QAbstractButton;
class QStackedWidget;
class QTabWidget;
class QProcess;
class QTemporaryFile;
class QComboBox;
class QPushButton;
class RosMapBridge;
class QImage;
class QString;

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

public slots:
    void onLiveMap(const QImage &image, double resolution, double originX, double originY,
                   double originYaw, const QString &frame);
    void onStaticMap(const QImage &image, double resolution, double originX, double originY,
                     double originYaw, const QString &frame);
    void onLivePose(double x, double y, double yaw, const QString &frame);
    void onLocalizationPose(double x, double y, double yaw, const QString &frame);
    void onGlobalCostmap(int width, int height, double resolution, double originX, double originY,
                         double originYaw, const QByteArray &data, const QString &frame);

private slots:
    void onOpenFolder();
    void onOpenRasterMap();
    void onOpenPcdMap();
    void onSaveRasterMap();
    void onSaveMask();
    void updateLeftTool(int id);
    void updateRasterShape(int id);
    void refreshToolLegend();
    void syncUndoRedoActions();
    void appendOperationLog(const QString &message);
    void onRasterStateChanged();
    void syncRasterFillVisibility();
    void startMode();
    void stopMode();
    void stopModeNow();
    void submitTask();
    void onNavigationGoalSelected(double x, double y, double yawRadians);
    void selectNavigationGoalTool();
    void cancelNavigationGoalSelection();
    void sendNavigationGoal();
    void readNavigationGoalProcess(QProcess *process);
    void saveMappingResults();
    void onGpsGoalRequested(double latitude, double longitude, double altitude);
    void connectRemote();
    void readRemoteTelemetry();

private:
    MapEditorView *view_ = nullptr;
    MapEditorView *mappingView_ = nullptr;
    QTabWidget *canvasTabs_ = nullptr;
    RosMapBridge *rosBridge_ = nullptr;
    QLabel *legendLabel_ = nullptr;
    QButtonGroup *leftToolGrp_ = nullptr;
    QButtonGroup *rasterShapeGrp_ = nullptr;
    QSlider *brushSlider_ = nullptr;
    QLabel *brushLabel_ = nullptr;
    QCheckBox *rasterFillCheck_ = nullptr;
    QAction *actUndo_ = nullptr;
    QAction *actRedo_ = nullptr;
    QStackedWidget *toolbarStack_ = nullptr;

    QGroupBox *helpGroup_ = nullptr;
    QPlainTextEdit *opLogEdit_ = nullptr;
    QComboBox *logNodeCombo_ = nullptr;
    QComboBox *logLevelCombo_ = nullptr;
    QPlainTextEdit *yamlPreview_ = nullptr;

    QAction *actShowRaster_ = nullptr;
    QAction *actShowMask_ = nullptr;
    QAction *actShowPcd_ = nullptr;
    QAction *actTranslate_ = nullptr;
    QAction *actRotate_ = nullptr;
    QString liveMapFrame_;
    double liveOriginX_ = 0.0;
    double liveOriginY_ = 0.0;
    bool liveMapReady_ = false;
    QString localizationFrame_;
    qint64 localizationPoseTimeMs_ = 0;
    qint64 liveMapReceiptTimeMs_ = 0;
    struct CostmapSnapshot {
        int width = 0;
        int height = 0;
        double resolution = 0.0;
        double originX = 0.0;
        double originY = 0.0;
        double originYaw = 0.0;
        QByteArray data;
        QString frame;
        qint64 receiptTimeMs = 0;
    } globalCostmap_;
    bool navigationGoalSelected_ = false;
    QTabWidget *modeTabs_ = nullptr;
    QLineEdit *namespaceEdit_ = nullptr;
    QComboBox *connectionMode_ = nullptr;
    QLineEdit *sshHostEdit_ = nullptr;
    QLineEdit *sshUserEdit_ = nullptr;
    QLineEdit *sshPortEdit_ = nullptr;
    QLineEdit *remoteDomainEdit_ = nullptr;
    QLineEdit *remoteProjectEdit_ = nullptr;
    QLabel *remoteStatus_ = nullptr;
    QProcess *remoteTelemetry_ = nullptr;
    QByteArray remoteTelemetryBuffer_;
    bool remoteConnected_ = false;
    QLineEdit *mapDirectoryEdit_ = nullptr;
    QString loadedRasterMapPath_;
    QLineEdit *pcdPathEdit_ = nullptr;
    QLineEdit *tomogramPathEdit_ = nullptr;
    QLineEdit *mapOutputEdit_ = nullptr;
    QLineEdit *oldPcdEdit_ = nullptr;
    QCheckBox *mappingAreaSearchCheck_ = nullptr;
    QComboBox *mapSourceCombo_ = nullptr;
    QDoubleSpinBox *gpsX_ = nullptr;
    QDoubleSpinBox *gpsY_ = nullptr;
    QDoubleSpinBox *gpsLat_ = nullptr;
    QDoubleSpinBox *gpsLon_ = nullptr;
    QDoubleSpinBox *gpsAlt_ = nullptr;
    QDoubleSpinBox *mappingX_ = nullptr;
    QDoubleSpinBox *mappingY_ = nullptr;
    QDoubleSpinBox *mappingLength_ = nullptr;
    QDoubleSpinBox *mappingWidth_ = nullptr;
    QDoubleSpinBox *networkX_ = nullptr;
    QDoubleSpinBox *networkY_ = nullptr;
    QDoubleSpinBox *networkZ_ = nullptr;
    QDoubleSpinBox *networkYaw_ = nullptr;
    QLabel *navigationGoalStatus_ = nullptr;
    QDoubleSpinBox *initialX_ = nullptr;
    QDoubleSpinBox *initialY_ = nullptr;
    QDoubleSpinBox *initialZ_ = nullptr;
    double initialYawRadians_ = 0.0;
    bool initialPoseSelected_ = false;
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
    bool initialPoseAllowed() const;
    QProcess *navProcess_ = nullptr;
    QProcess *taskProcess_ = nullptr;
    QProcess *saveProcess_ = nullptr;
    QProcess *navigationGoalProcess_ = nullptr;
    QVector<QProcess *> navigationGoalProcesses_;
    bool navigationGoalSubmitting_ = false;
    bool navigationGoalAccepted_ = false;
    QProcess *rvizProcess_ = nullptr;
    QTemporaryFile *rvizConfigFile_ = nullptr;
    qint64 navProcessGroupId_ = 0;
    qint64 taskProcessGroupId_ = 0;
    qint64 saveProcessGroupId_ = 0;
    qint64 rvizProcessGroupId_ = 0;
    QString activeMode_;
    QStringList pendingTaskArgs_;
    QString saveOutputBuffer_;
    bool mappingSaveOnTaskFinish_ = false;
    bool stopAfterMappingSave_ = false;
    QString navigationGoalOutput_;
    QStringList navigationProcessLogSources_;
    QStringList stoppedLogSources_;
    struct LogEntry {
        QString source;
        int level;
        QString line;
    };
    QVector<LogEntry> logEntries_;
    void appendLog(const QString &source, int level, const QString &message);
    void removeLogsForStoppedNodes(const QStringList &nodeNames);
    void refreshLogDisplay();
    bool logMatchesFilter(const LogEntry &entry) const;
    void launchTask();
    void logProcess(QProcess *process, const QString &name);
    QString selectedMode() const;
    bool remoteMode() const;
    QStringList sshArguments(const QString &command, bool tty = false) const;
    QString remoteRosCommand(const QStringList &args) const;
    QString remoteDdsEnvironment() const;
    QString navigationPath(const QString &path);
    void loadSelectedPcdPreview();
    void browseRemoteMapDirectory();
    void selectMapDirectory(const QString &directory);
    void startRosProcess(QProcess *process, const QStringList &args);
    void startLocalRviz();
    void stopLocalRviz();
    void stopRemoteNavigationProcesses();
    bool requireRemoteConnection();
    QString currentMapFrame() const;
    bool runRosCommand(const QStringList &args, QByteArray *standardOutput,
                       QByteArray *standardError, int timeoutMs = 6000) const;
    bool validateNavigationGoal(QString *reason);
    void setConnectionEditable(bool editable);
};
