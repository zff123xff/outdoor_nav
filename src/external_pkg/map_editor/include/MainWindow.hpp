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
#include <QString>
#include <QStringList>
#include <QVector>

class TopoEditorView;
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
class QComboBox;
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
    void onLiveMap(const QImage &image, double resolution, double originX, double originY, const QString &frame);
    void onLivePose(double x, double y, double yaw, const QString &frame);

private slots:
    void onOpen();
    void onSave();
    void onSaveAs();
    void onOpenFolder();
    void onOpenRasterMap();
    void onSaveRasterMap();
    void onSaveMask();
    void updateLeftTool(int id);
    void updateRasterShape(int id);
    void refreshToolLegend();
    void syncUndoRedoActions();
    void syncMapConfigFromView();
    void onCoordButtonClicked(QAbstractButton *btn);
    void onOriginEdited();
    void onFindJump();
    void onLocatePrev();
    void onLocateNext();
    void appendOperationLog(const QString &message);
    void onRasterStateChanged();
    void syncRasterFillVisibility();
    void startMode();
    void stopMode();
    void submitTask();
    void saveMappingResults();
    void onMapGoalRequested(double x, double y, double z);
    void onGpsGoalRequested(double latitude, double longitude, double altitude);

private:
    enum class LocateNavKind { None, Node, Edge };

    bool runOriginSetupDialog(double *outLatDeg, double *outLonDeg, double *outAltM);
    void locateStep(int delta);
    void resetLocateNavigation();
    bool confirmSaveDespiteDisconnectedTopo();

    TopoEditorView *view_ = nullptr;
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

    QGroupBox *mapConfigGroup_ = nullptr;
    QGroupBox *viewLocateGroup_ = nullptr;
    QGroupBox *helpGroup_ = nullptr;
    QButtonGroup *coordButtonGroup_ = nullptr;
    QRadioButton *radioCoordLocal_ = nullptr;
    QRadioButton *radioCoordGeo_ = nullptr;
    QWidget *originPanel_ = nullptr;
    QDoubleSpinBox *originLon_ = nullptr;
    QDoubleSpinBox *originLat_ = nullptr;
    QDoubleSpinBox *originAlt_ = nullptr;
    bool suppressOriginSync_ = false;

    QLineEdit *findNodeIdEdit_ = nullptr;
    QLineEdit *findEdgeIdEdit_ = nullptr;
    QPlainTextEdit *opLogEdit_ = nullptr;
    QComboBox *logNodeCombo_ = nullptr;
    QComboBox *logLevelCombo_ = nullptr;
    QPlainTextEdit *yamlPreview_ = nullptr;

    QAction *actShowRaster_ = nullptr;
    QAction *actShowMask_ = nullptr;
    QAction *actTranslate_ = nullptr;
    QAction *actRotate_ = nullptr;
    QMenu *subMapMenu_ = nullptr;

    LocateNavKind locateNavKind_ = LocateNavKind::None;
    int locateAnchorId_ = 0;
    QString liveMapFrame_;
    double liveOriginX_ = 0.0;
    double liveOriginY_ = 0.0;
    bool liveMapReady_ = false;
    QTabWidget *modeTabs_ = nullptr;
    QLineEdit *namespaceEdit_ = nullptr;
    QLineEdit *mapDirectoryEdit_ = nullptr;
    QLineEdit *mapOutputEdit_ = nullptr;
    QLineEdit *oldPcdEdit_ = nullptr;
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
    QProcess *navProcess_ = nullptr;
    QProcess *taskProcess_ = nullptr;
    QProcess *saveProcess_ = nullptr;
    qint64 navProcessGroupId_ = 0;
    qint64 taskProcessGroupId_ = 0;
    qint64 saveProcessGroupId_ = 0;
    QString activeMode_;
    QStringList pendingTaskArgs_;
    struct LogEntry {
        QString source;
        int level;
        QString line;
    };
    QVector<LogEntry> logEntries_;
    void appendLog(const QString &source, int level, const QString &message);
    void refreshLogDisplay();
    bool logMatchesFilter(const LogEntry &entry) const;
    void launchTask();
    void logProcess(QProcess *process, const QString &name);
    QString selectedMode() const;
};
