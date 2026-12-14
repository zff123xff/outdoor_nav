/**
******************************************************************************
*
* @file       MapEditorView.hpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      栅格地图显示与编辑画布。
*
*****************************************************************************/

#pragma once

#include "pgm_io.hpp"
#include "map_yaml.hpp"

#include <QEvent>
#include <QPoint>
#include <QGraphicsView>
#include <QPointF>
#include <QPixmap>
#include <QRectF>
#include <QString>
#include <QTimer>
#include <QVector>
#include <QSet>
#include <QImage>


class QFocusEvent;
class QGraphicsItem;
class QGraphicsTextItem;
class QKeyEvent;
class QLabel;
class QGraphicsEllipseItem;
class QGraphicsLineItem;
class QGraphicsPixmapItem;

class MapEditorView : public QGraphicsView
{
    Q_OBJECT
public:
    enum class Tool { Select, Measure, InitialPose, NavigationGoal,
                      RasterPaint, RasterErase, RasterUnscan, RasterMask };
    enum class RasterShape { Point, Line, Rect, Polygon };

    explicit MapEditorView(QWidget *parent = nullptr);

    void setTool(Tool t);
    Tool tool() const { return tool_; }

    void newProject();
    bool loadPcdMap(const QString &pcdPath, QString *error = nullptr);
    bool hasPcdMap() const { return !pcdImage_.isNull(); }
    bool hasMapData() const { return hasPcdMap() || !liveMapImage_.isNull() || static_cast<bool>(pgm_); }
    void setShowPcd(bool on);
    bool showPcd() const { return showPcd_; }
    bool isStaticGridCellFree(double x, double y, QString *reason = nullptr) const;
    bool isLiveGridCellFree(double x, double y, QString *reason = nullptr) const;
    bool hasLiveGrid() const { return !liveMapImage_.isNull(); }
    bool hasStaticGrid() const { return static_cast<bool>(pgm_); }
    void setNavigationGoalMarker(double x, double y, double yawRadians);
    void clearNavigationGoalMarker();
    // ---- 栅格地图 ----

    bool hasRasterMap() const;
    void setLiveOccupancyMap(const QImage &image, double resolution, double originX, double originY,
                             double originYaw = 0.0);
    void fitLiveMap();
    void setLiveRobotPose(double x, double y, double yaw);
    void setInitialPoseMarker(double x, double y, double yawRadians);
    bool loadRasterMap(const QString &yamlPath, QString *err = nullptr);
    bool saveRasterMap(const QString &yamlAbsDir, const QString &pgmFilename, QString *err = nullptr);
    bool saveMaskMap(const QString &yamlAbsDir, const QString &pgmFilename, QString *err = nullptr);

    void setShowRaster(bool on);
    bool showRaster() const { return showRaster_; }
    void setShowMask(bool on);
    bool showMask() const { return showMask_; }

    void setRasterShape(RasterShape s) { rasterShape_ = s; }
    RasterShape rasterShape() const { return rasterShape_; }
    void setRasterFill(bool on) { rasterFill_ = on; }
    bool rasterFill() const { return rasterFill_; }
    void setBrushRadius(int r);
    int brushRadius() const { return brushRadius_; }

    bool canUndoRaster() const;
    bool canRedoRaster() const;

    void translateMapData(double dx, double dy);
    void rotateMapData(double cx, double cy, double angleDeg);

    RosMapYaml rasterYaml() const { return yaml_; }

    /// 将世界坐标 (米) 转换为 PGM 像素索引，失败返回 -1；yaw=0 简化
    int worldToPixelIdx(const QPointF &worldPt) const;
    /// 由像素索引返回世界坐标（像素中心，米）
    QPointF pixelIdxToWorld(int idx) const;

public slots:
    void zoomIn();
    void zoomOut();
    void zoomReset();

    // 栅格 undo/redo
    void undoRaster();
    void redoRaster();

signals:
    void undoRedoAvailabilityChanged();
    void operationLogged(const QString &message);
    void rasterStateChanged();
    void initialPoseSelected(double x, double y, double yawRadians);
    void initialPoseCleared();
    void navigationGoalSelected(double x, double y, double yawRadians);
    void navigationGoalSelectionCanceled();

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void enterEvent(QEvent *event) override;
    void leaveEvent(QEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void focusOutEvent(QFocusEvent *event) override;

private:
    struct PixelChange {
        bool isMask = false;
        int idx = 0;
        quint16 prev = 0;
        quint16 next = 0;
    };

    void rebuildScene();
    void clearMeasureOverlay();
    void updateMeasureVisual(const QPointF &sceneA, const QPointF &sceneB);
    void updateInitialPoseVisual(const QPointF &sceneA, const QPointF &sceneB);
    void updateNavigationGoalVisual();
    void rebuildPcdItem();
    void updateCursorHud(const QPoint &viewportPos);
    QPointF sceneToWorld(const QPointF &scenePt) const;
    QPointF worldToScene(const QPointF &w) const;
    void clearSpacePanState();
    void updateSpacePanCursor();

    // ---- 栅格渲染 ----
    void rebuildRasterCaches();
    void rebuildRasterItem();
    void rebuildLiveOverlay();
    void rebuildLiveRobotOverlay();
    QPixmap buildMapPixmap() const;
    QPixmap buildMaskPixmap() const;

    // ---- 栅格编辑 ----
    void beginRasterStroke();
    void finishRasterStroke();
    void setPixelWithUndo(int idx, quint16 val, bool isMask);
    void applyRasterBrushAtCanvas(const QPointF &canvasPt);
    void commitRasterLine(const QPointF &a, const QPointF &b);
    void commitRasterRect(const QPointF &a, const QPointF &b);
    void commitRasterPolyline();
    void commitRasterPolygon();
    void rasterFillPixels(const QVector<int> &idxs, bool isMask);
    void rasterFillPolygonInterior(const QVector<int> &outlineIdxs);
    QVector<int> pixelsInRadius(int centerIdx) const;
    void thickLinePixelIdxs(int idxA, int idxB, QVector<int> &out) const;
    void updateRasterCursorCircle(const QPointF &worldPos);
    void clearRasterCursorCircle();
    void rotatePgmAndMask(double cx, double cy, double cosA, double sinA);

    Tool tool_ = Tool::Select;

    bool measureDragging_ = false;
    QPointF measureAnchorScene_;
    QGraphicsLineItem *measureLine_ = nullptr;
    QGraphicsTextItem *measureText_ = nullptr;
    QGraphicsPathItem *initialPoseArrow_ = nullptr;
    QPointF initialPoseAnchorScene_;
    bool initialPoseDragging_ = false;
    bool hasInitialPoseMarker_ = false;
    double initialMarkerX_ = 0.0;
    double initialMarkerY_ = 0.0;
    double initialMarkerYaw_ = 0.0;
    QGraphicsPathItem *navigationGoalArrow_ = nullptr;
    QPointF navigationGoalAnchorScene_;
    QPointF navigationGoalPreviewEndScene_;
    bool navigationGoalDragging_ = false;
    bool hasNavigationGoalMarker_ = false;
    double navigationGoalX_ = 0.0;
    double navigationGoalY_ = 0.0;
    double navigationGoalYaw_ = 0.0;
    QTimer measureClearTimer_;
    QLabel *cursorHud_ = nullptr;

    bool spaceDown_ = false;
    bool spacePanDragging_ = false;
    QPoint spacePanLastPos_;

    // ---- 栅格数据 ----
    std::unique_ptr<PgmImage> pgm_;
    RosMapYaml yaml_;
    QByteArray mask_;
    bool showRaster_ = true;
    bool showMask_ = true;
    bool showPcd_ = true;
    QPixmap mapCache_;
    QPixmap maskCache_;
    QImage pcdImage_;
    double pcdResolution_ = 0.05;
    double pcdMinX_ = 0.0;
    double pcdMaxY_ = 0.0;
    QGraphicsPixmapItem *pcdPixmapItem_ = nullptr;

    QGraphicsPixmapItem *liveMapItem_ = nullptr;
    QGraphicsEllipseItem *liveRobotItem_ = nullptr;
    QGraphicsLineItem *liveRobotHeading_ = nullptr;
    QGraphicsLineItem *liveOriginX_ = nullptr;
    QGraphicsLineItem *liveOriginY_ = nullptr;
    double liveMapResolution_ = 0.05;
    QImage liveMapImage_;
    bool liveMapAutoFitDone_ = false;
    double liveMapOriginX_ = 0.0;
    double liveMapOriginY_ = 0.0;
    double liveMapOriginYaw_ = 0.0;
    bool liveRobotPoseValid_ = false;
    double liveRobotX_ = 0.0;
    double liveRobotY_ = 0.0;
    double liveRobotYaw_ = 0.0;

    // 场景中的栅格/遮罩图元（rebuildRasterItem 维护）
    QGraphicsPixmapItem *rasterPixmapItem_ = nullptr;
    QGraphicsPixmapItem *maskPixmapItem_ = nullptr;

    // 栅格编辑状态
    RasterShape rasterShape_ = RasterShape::Point;
    int brushRadius_ = 2;
    bool rasterFill_ = false;
    bool rasterDragging_ = false;
    QPointF rasterLineStart_;       // 世界坐标
    QPointF rasterLastWorld_;       // 世界坐标，自由绘制用
    QPointF rasterPreviewA_;        // line/rect 预览起点，世界坐标
    QPointF rasterPreviewB_;        // line/rect 预览终点，世界坐标
    QVector<QPointF> rasterPolyDraft_;  // polyline/polygon 顶点，世界坐标
    QGraphicsPathItem *rasterPreviewItem_ = nullptr;
    QGraphicsEllipseItem *rasterCursorCircle_ = nullptr;
    QGraphicsPathItem *rasterDraftItem_ = nullptr;

    // 栅格 undo
    QVector<PixelChange> activeStroke_;
    QVector<QVector<PixelChange>> undoStackRaster_;
    QVector<QVector<PixelChange>> redoStackRaster_;
    QSet<int> touchedPgm_;
    QSet<int> touchedMask_;
    static constexpr int kMaxRasterUndo = 100;

    static constexpr double kScale = 40.0;
};
