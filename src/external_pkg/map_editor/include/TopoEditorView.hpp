/**
******************************************************************************
*
* @file       TopoEditorView.hpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      路网拓扑 QGraphicsView 编辑画布：节点/边/区域绘制与交互，栅格底图显示与编辑。
*
*****************************************************************************/

#pragma once

#include "region_io.hpp"
#include "pgm_io.hpp"
#include "map_yaml.hpp"

#include <QEvent>
#include <QPoint>
#include <QGraphicsView>
#include <QPair>
#include <QPointF>
#include <QPixmap>
#include <QRectF>
#include <QString>
#include <QTimer>
#include <QVector>
#include <QSet>
#include <QImage>

#include "topo_map.hpp"

class QFocusEvent;
class QGraphicsItem;
class QGraphicsTextItem;
class QKeyEvent;
class QLabel;
class QGraphicsEllipseItem;
class QGraphicsLineItem;
class QGraphicsPixmapItem;

class TopoEditorView : public QGraphicsView
{
    Q_OBJECT
public:
    enum class Tool { Select, AddNode, AddEdge, KeepoutPoly, PassablePoly, Measure,
                      RasterPaint, RasterErase, RasterUnscan, RasterMask };
    enum class RasterShape { Point, Line, Rect, Polygon };

    explicit TopoEditorView(QWidget *parent = nullptr);

    void setActiveMapId(int mapId);
    int activeMapId() const { return mapId_; }
    QVector<QPair<int, QString>> subMapOptions() const;

    void setTool(Tool t);
    Tool tool() const { return tool_; }

    void newProject();
    bool loadProject(const QString &path, QString *err = nullptr);
    bool saveProject(const QString &path, QString *err = nullptr);
    QString currentPath() const { return path_; }
    void setCurrentPath(const QString &p) { path_ = p; }

    bool canUndo() const;
    bool canRedo() const;

    /// 无向图意义下路网是否全连通
    bool isUndirectedTopoConnected() const { return topo_.isUndirectedTopoConnected(); }
    int undirectedTopoComponentCount() const { return topo_.countUndirectedTopoComponents(); }

    bool useLlaCoordinates() const { return topo_.useLlaCoordinates; }
    bool refLlaValid() const { return topo_.refLlaValid; }
    double refLatDeg() const { return topo_.refLatDeg; }
    double refLonDeg() const { return topo_.refLonDeg; }
    double refAltM() const { return topo_.refAltM; }

    void activateLlaModeWithOrigin(double latDeg, double lonDeg, double altM);
    void resumeLlaModeWithStoredRef();
    void commitReferenceAndRecomputeNodes(double latDeg, double lonDeg, double altM);

    bool focusViewOnNodeId(int nodeId);
    bool focusViewOnEdgeId(int edgeId);
    bool focusViewOnNodeAndEdge(int nodeId, int edgeId);

    bool stepVisibleNodeId(int fromId, int delta, int *outId) const;
    bool stepVisibleEdgeId(int fromId, int delta, int *outId) const;

    // ---- 栅格地图 ----

    bool hasRasterMap() const;
    void setLiveOccupancyMap(const QImage &image, double resolution, double originX, double originY);
    void setLiveRobotPose(double x, double y, double yaw);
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

    void snapNodesToGrid(double step);

    void translateMapData(double dx, double dy);
    void rotateMapData(double cx, double cy, double angleDeg);

    RosMapYaml rasterYaml() const { return yaml_; }

    /// 将世界坐标 (米) 转换为 PGM 像素索引，失败返回 -1；yaw=0 简化
    int worldToPixelIdx(const QPointF &worldPt) const;
    /// 由像素索引返回世界坐标（像素中心，米）
    QPointF pixelIdxToWorld(int idx) const;

public slots:
    void undo();
    void redo();
    void finishPolygon();
    void deleteSelection();
    void zoomIn();
    void zoomOut();
    void zoomReset();
    void setUseLlaCoordinates(bool on);

    // 栅格 undo/redo
    void undoRaster();
    void redoRaster();

signals:
    void mapGoalRequested(double x, double y, double z);
    void gpsGoalRequested(double latitude, double longitude, double altitude);
    void undoRedoAvailabilityChanged();
    void useLlaCoordinatesChanged();
    void operationLogged(const QString &message);
    void rasterStateChanged();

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
    struct MapSnapshot {
        TopoMap topo;
        QVector<RegionPolygon> regions;
    };

    struct PixelChange {
        bool isMask = false;
        int idx = 0;
        quint16 prev = 0;
        quint16 next = 0;
    };

    void recordUndoCheckpoint();
    void clearUndoHistory();
    void rebuildScene();
    void updatePolyDraft();
    bool tryNodeScenePos(int nodeId, QPointF *outScene) const;
    bool tryEdgeSceneRect(int edgeId, QRectF *outRect) const;
    void updateEdgePreview(const QPointF &cursorScene);
    void clearEdgePreview();
    void clearMeasureOverlay();
    void updateMeasureVisual(const QPointF &sceneA, const QPointF &sceneB);
    void updateCursorHud(const QPoint &viewportPos);
    QPointF sceneToWorld(const QPointF &scenePt) const;
    QPointF worldToScene(const QPointF &w) const;
    int nextNodeId() const;
    int nextEdgeId() const;
    int nextRegionId() const;
    QGraphicsItem *nodeItemAt(const QPointF &scenePos) const;
    int nodeIdFromItem(QGraphicsItem *it) const;
    QGraphicsItem *topoHitItemAt(const QPointF &scenePos) const;
    void showSelectContextMenu(const QPoint &viewportPos, QGraphicsItem *hit);
    void publishGoalPoseMapFrame(double eastM, double northM, double upM);
    bool tryResolveNodeWgs84Lla(int nodeId, double *latDeg, double *lonDeg, double *altM) const;
    void publishGpGoalNavSatFix(double latDeg, double lonDeg, double altM);
    bool tryRosSetupBashPrefix(QString *outPrefix, QString *errOut) const;
    void deleteTopoNodeId(int id);
    void deleteTopoEdgeId(int edgeId);
    void openEditNodeDialog(int nodeId);
    void openEditEdgeDialog(int edgeId);
    void clearSpacePanState();
    void updateSpacePanCursor();

    double sceneToViewportScale() const;
    double effectiveNodeRadiusScene() const;
    void updateTopoNodeVisualScale();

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

    TopoMap topo_;
    QVector<RegionPolygon> regions_;
    QString path_;
    int mapId_ = -1;
    Tool tool_ = Tool::Select;

    int edgePickA_ = -1;
    QVector<QPointF> polyDraft_;
    bool polyIsKeepout_ = true;
    QGraphicsPathItem *draftItem_ = nullptr;
    QGraphicsLineItem *edgePreviewLine_ = nullptr;

    bool measureDragging_ = false;
    QPointF measureAnchorScene_;
    QGraphicsLineItem *measureLine_ = nullptr;
    QGraphicsTextItem *measureText_ = nullptr;
    QTimer measureClearTimer_;
    QLabel *cursorHud_ = nullptr;

    QVector<MapSnapshot> undoStack_;
    QVector<MapSnapshot> redoStack_;

    bool spaceDown_ = false;
    bool spacePanDragging_ = false;
    QPoint spacePanLastPos_;

    // ---- 栅格数据 ----
    std::unique_ptr<PgmImage> pgm_;
    RosMapYaml yaml_;
    QByteArray mask_;
    bool showRaster_ = true;
    bool showMask_ = true;
    QPixmap mapCache_;
    QPixmap maskCache_;

    QGraphicsPixmapItem *liveMapItem_ = nullptr;
    QGraphicsEllipseItem *liveRobotItem_ = nullptr;
    QGraphicsLineItem *liveRobotHeading_ = nullptr;
    QGraphicsLineItem *liveOriginX_ = nullptr;
    QGraphicsLineItem *liveOriginY_ = nullptr;
    double liveMapResolution_ = 0.05;
    QImage liveMapImage_;
    double liveMapOriginX_ = 0.0;
    double liveMapOriginY_ = 0.0;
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
    static constexpr int kMaxUndo = 100;
};
