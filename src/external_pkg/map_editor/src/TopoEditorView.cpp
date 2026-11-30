/**
******************************************************************************
*
* @file       TopoEditorView.cpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      路网拓扑画布：场景重建、工具交互与节点/边编辑对话框。
*
*****************************************************************************/

#include "TopoEditorView.hpp"

#include "region_io.hpp"

#include <QAction>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFont>
#include <QFormLayout>
#include <QGraphicsEllipseItem>
#include <QGraphicsItem>
#include <QGraphicsTextItem>
#include <QGraphicsLineItem>
#include <QGraphicsPolygonItem>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QGraphicsPathItem>
#include <QFocusEvent>
#include <QKeyEvent>
#include <QQueue>
#include <QLabel>
#include <QMenu>
#include <QMessageBox>
#include <QMouseEvent>
#include <QLocale>
#include <QProcess>
#include <QPainter>
#include <QFontMetrics>
#include <QPainterPath>
#include <QPen>
#include <QRectF>
#include <QCursor>
#include <QTransform>
#include <QWheelEvent>
#include <QTimer>
#include <QVBoxLayout>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStackedWidget>

#include <QHash>
#include <QtGlobal>

#include <algorithm>
#include <cmath>

namespace {

int topoTextAdvance(const QFontMetrics &fm, const QString &s)
{
#if QT_VERSION >= QT_VERSION_CHECK(5, 11, 0)
    return fm.horizontalAdvance(s);
#else
    return fm.width(s);
#endif
}

constexpr int kDataKind = 0; // "node" / "edge" / "region"
constexpr int kDataId = 1;

QString kindNode() { return QStringLiteral("node"); }
QString kindEdge() { return QStringLiteral("edge"); }
QString kindRegion() { return QStringLiteral("region"); }

/// 从图元关联的视图变换估计「场景长度 → 屏幕像素」的缩放（与 TopoEditorView::sceneToViewportScale 一致）
static double viewportScaleFromItemScene(const QGraphicsItem *item)
{
    if (!item || !item->scene())
        return 1.0;
    const QList<QGraphicsView *> vs = item->scene()->views();
    if (vs.isEmpty())
        return 1.0;
    const QTransform m = vs.first()->viewportTransform();
    const double ax = std::hypot(m.m11(), m.m12());
    const double ay = std::hypot(m.m21(), m.m22());
    return std::max(std::max(ax, ay), 1e-9);
}

/// 与 TopoEditorView::effectiveNodeRadiusScene 相同：目标屏上直径 kTopoNodeTargetDiamPx，半径夹紧在场景坐标
constexpr double kTopoNodeTargetDiamPx = 18.0;
constexpr double kTopoNodeRadiusSceneMin = 4.0;
constexpr double kTopoNodeRadiusSceneMax = 220.0;

static double sceneTopoNodeRadiusFromViewScale(double s)
{
    const double r = 0.5 * kTopoNodeTargetDiamPx / std::max(s, 1e-9);
    return std::clamp(r, kTopoNodeRadiusSceneMin, kTopoNodeRadiusSceneMax);
}

/// 标签像素高与节点直径（场景/物品坐标下 2*nr）成固定比，缩放与圆圈一致
constexpr double kTopoIdFontHeightOverNodeDiameter = 0.52;

static QFont topoIdFontForSceneNodeRadius(double radiusScene)
{
    const double diam = 2.0 * std::max(radiusScene, 1e-6);
    const double px = std::clamp(kTopoIdFontHeightOverNodeDiameter * diam, 3.0, 512.0);
    QFont f;
    f.setPixelSize(std::max(1, static_cast<int>(std::lround(px))));
    f.setBold(true);
    return f;
}

// 在同一 paint() 里先画圆/线再画字，避免子项 Text 被压在填充色下面；AlignCenter 对齐圆心与线段中点
class TopoNodeEllipseItem final : public QGraphicsEllipseItem {
public:
    TopoNodeEllipseItem(qreal x, qreal y, qreal w, qreal h, int id)
        : QGraphicsEllipseItem(x, y, w, h)
        , id_(id)
    {
    }

    void setSceneSizedRectAndPen(const QPointF &c, double nr, const QPen &pen)
    {
        prepareGeometryChange();
        setRect(c.x() - nr, c.y() - nr, 2 * nr, 2 * nr);
        setPen(pen);
    }

    QRectF boundingRect() const override
    {
        const QRectF er = QGraphicsEllipseItem::boundingRect();
        const double nr = er.width() * 0.5;
        const QFontMetrics fm(topoIdFontForSceneNodeRadius(nr));
        const QString s = QString::number(id_);
        QRectF tr(0, 0, topoTextAdvance(fm, s), fm.height());
        tr.moveCenter(er.center());
        return er.united(tr);
    }

    void paint(QPainter *p, const QStyleOptionGraphicsItem *opt, QWidget *w) override
    {
        QGraphicsEllipseItem::paint(p, opt, w);
        const QRectF r = rect();
        p->save();
        const QPointF c = r.center();
        p->translate(c);
        p->scale(1, -1);
        p->translate(-c);
        const QFont font = topoIdFontForSceneNodeRadius(r.width() * 0.5);
        p->setFont(font);
        p->setPen(QPen(QColor(28, 28, 36)));
        p->drawText(r, Qt::AlignCenter, QString::number(id_));
        p->restore();
    }

private:
    int id_;
};

class TopoEdgeLineItem final : public QGraphicsLineItem {
public:
    explicit TopoEdgeLineItem(const QLineF &line, int id)
        : QGraphicsLineItem(line)
        , id_(id)
    {
    }

    void notifyIdLabelScaleChanged()
    {
        prepareGeometryChange();
    }

    QRectF boundingRect() const override
    {
        QRectF br = QGraphicsLineItem::boundingRect();
        const double nr = sceneTopoNodeRadiusFromViewScale(viewportScaleFromItemScene(this));
        const QFontMetrics fm(topoIdFontForSceneNodeRadius(nr));
        const QString s = QString::number(id_);
        QRectF tr(0, 0, topoTextAdvance(fm, s), fm.height());
        const QLineF ln = line();
        tr.moveCenter((ln.p1() + ln.p2()) * 0.5);
        return br.united(tr);
    }

    void paint(QPainter *p, const QStyleOptionGraphicsItem *opt, QWidget *w) override
    {
        QGraphicsLineItem::paint(p, opt, w);
        const QLineF ln = line();
        const QPointF mid = (ln.p1() + ln.p2()) * 0.5;
        const QString s = QString::number(id_);
        const double nr = sceneTopoNodeRadiusFromViewScale(viewportScaleFromItemScene(this));
        const QFont font = topoIdFontForSceneNodeRadius(nr);
        const QFontMetrics fm(font);
        QRectF tr(0, 0, topoTextAdvance(fm, s), fm.height());
        tr.moveCenter(mid);
        p->save();
        p->translate(mid);
        p->scale(1, -1);
        p->translate(-mid);
        p->setFont(font);
        p->setPen(QPen(QColor(28, 28, 36)));
        p->drawText(tr, Qt::AlignCenter, s);
        p->restore();
    }

private:
    int id_;
};

} // namespace

TopoEditorView::TopoEditorView(QWidget *parent)
    : QGraphicsView(parent)
    , measureClearTimer_(this)
{
    setScene(new QGraphicsScene(this));
    setRenderHint(QPainter::Antialiasing, true);
    setDragMode(QGraphicsView::RubberBandDrag);
    setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    setMouseTracking(true); // 添加边时无按键移动也要更新虚线预览
    setFocusPolicy(Qt::StrongFocus);
    measureClearTimer_.setSingleShot(true);
    QObject::connect(&measureClearTimer_, &QTimer::timeout, this, [this] { clearMeasureOverlay(); });
    scale(1, -1); // 世界 Y 向上

    cursorHud_ = new QLabel(viewport());
    cursorHud_->setAttribute(Qt::WA_TransparentForMouseEvents);
    cursorHud_->setStyleSheet(
        QStringLiteral("QLabel { background-color: rgba(32,32,32,210); color: #f5f5f5; padding: 3px 8px; "
                       "border-radius: 4px; font-size: 11px; }"));
    cursorHud_->hide();

    newProject();
}

void TopoEditorView::setActiveMapId(int mapId)
{
    const bool changed = (mapId_ != mapId);
    mapId_ = mapId;
    rebuildScene();
    if (!changed)
        return;
    if (mapId < 0)
        emit operationLogged(tr("子图显示：全部"));
    else
        emit operationLogged(tr("子图显示：地图 ID %1").arg(mapId));
}

QVector<QPair<int, QString>> TopoEditorView::subMapOptions() const
{
    QVector<QPair<int, QString>> opts;
    opts.reserve(static_cast<int>(topo_.subMaps.size()));
    for (const auto &sm : topo_.subMaps)
        opts.append(qMakePair(sm.id, QString::fromStdString(sm.name)));
    return opts;
}

void TopoEditorView::zoomIn()
{
    constexpr double kFactor = 1.15;
    scale(kFactor, kFactor);
    updateTopoNodeVisualScale();
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

void TopoEditorView::zoomOut()
{
    constexpr double kFactor = 1.15;
    scale(1.0 / kFactor, 1.0 / kFactor);
    updateTopoNodeVisualScale();
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

void TopoEditorView::zoomReset()
{
    resetTransform();
    scale(1.0, -1.0);
    updateTopoNodeVisualScale();
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

void TopoEditorView::setTool(Tool t)
{
    clearMeasureOverlay();
    clearEdgePreview();
    // 清除栅格预览
    if (rasterPreviewItem_) {
        scene()->removeItem(rasterPreviewItem_);
        delete rasterPreviewItem_;
        rasterPreviewItem_ = nullptr;
    }
    clearRasterCursorCircle();
    if (rasterDraftItem_) {
        scene()->removeItem(rasterDraftItem_);
        delete rasterDraftItem_;
        rasterDraftItem_ = nullptr;
    }
    rasterPolyDraft_.clear();
    rasterDragging_ = false;
    tool_ = t;
    edgePickA_ = -1;
    polyDraft_.clear();
    if (draftItem_) {
        scene()->removeItem(draftItem_);
        delete draftItem_;
        draftItem_ = nullptr;
    }
    const bool isRaster = (t == Tool::RasterPaint || t == Tool::RasterErase ||
                           t == Tool::RasterUnscan || t == Tool::RasterMask);
    setDragMode((t == Tool::Select && !isRaster) ? QGraphicsView::RubberBandDrag : QGraphicsView::NoDrag);
    updatePolyDraft();
}

QPointF TopoEditorView::sceneToWorld(const QPointF &scenePt) const
{
    return QPointF(scenePt.x() / kScale, scenePt.y() / kScale);
}

QPointF TopoEditorView::worldToScene(const QPointF &w) const
{
    return QPointF(w.x() * kScale, w.y() * kScale);
}

double TopoEditorView::sceneToViewportScale() const
{
    const QTransform m = viewportTransform();
    const double ax = std::hypot(m.m11(), m.m12());
    const double ay = std::hypot(m.m21(), m.m22());
    return std::max(std::max(ax, ay), 1e-9);
}

double TopoEditorView::effectiveNodeRadiusScene() const
{
    return sceneTopoNodeRadiusFromViewScale(sceneToViewportScale());
}

void TopoEditorView::updateTopoNodeVisualScale()
{
    if (!scene())
        return;
    const double nr = effectiveNodeRadiusScene();
    const double pw = std::clamp(2.2 / sceneToViewportScale(), 0.6, 8.0);
    const QList<QGraphicsItem *> lst = scene()->items();
    for (QGraphicsItem *it : lst) {
        if (it->data(kDataKind).toString() != kindNode())
            continue;
        auto *el = qgraphicsitem_cast<TopoNodeEllipseItem *>(it);
        if (!el)
            continue;
        const QPointF c = el->rect().center();
        el->setSceneSizedRectAndPen(c, nr, QPen(Qt::black, pw));
    }
    for (QGraphicsItem *it : lst) {
        if (it->data(kDataKind).toString() != kindEdge())
            continue;
        auto *ln = qgraphicsitem_cast<TopoEdgeLineItem *>(it);
        if (!ln)
            continue;
        ln->notifyIdLabelScaleChanged();
        ln->update();
    }
}

int TopoEditorView::nextNodeId() const
{
    int m = -1;
    for (const auto &n : topo_.nodes)
        m = std::max(m, n.id);
    return m + 1;
}

int TopoEditorView::nextEdgeId() const
{
    int m = -1;
    for (const auto &e : topo_.edges)
        m = std::max(m, e.id);
    return m + 1;
}

int TopoEditorView::nextRegionId() const
{
    int m = -1;
    for (const RegionPolygon &r : regions_)
        m = std::max(m, r.id);
    return m + 1;
}

QGraphicsItem *TopoEditorView::nodeItemAt(const QPointF &scenePos) const
{
    const QList<QGraphicsItem *> items = scene()->items(scenePos);
    for (QGraphicsItem *it : items) {
        for (QGraphicsItem *cur = it; cur; cur = cur->parentItem()) {
            if (cur->data(kDataKind).toString() == kindNode())
                return cur;
        }
    }
    return nullptr;
}

int TopoEditorView::nodeIdFromItem(QGraphicsItem *it) const
{
    if (!it || it->data(kDataKind).toString() != kindNode())
        return -1;
    return it->data(kDataId).toInt();
}

QGraphicsItem *TopoEditorView::topoHitItemAt(const QPointF &scenePos) const
{
    const QList<QGraphicsItem *> lst = scene()->items(scenePos);
    for (QGraphicsItem *it : lst) {
        for (QGraphicsItem *cur = it; cur; cur = cur->parentItem()) {
            const QString k = cur->data(kDataKind).toString();
            if (k == kindNode() || k == kindEdge())
                return cur;
        }
    }
    return nullptr;
}

bool TopoEditorView::canUndo() const
{
    return !undoStack_.isEmpty();
}

bool TopoEditorView::canRedo() const
{
    return !redoStack_.isEmpty();
}

void TopoEditorView::recordUndoCheckpoint()
{
    MapSnapshot s;
    s.topo = topo_;
    s.regions = regions_;
    undoStack_.push_back(std::move(s));
    if (undoStack_.size() > kMaxUndo)
        undoStack_.removeFirst();
    redoStack_.clear();
    emit undoRedoAvailabilityChanged();
}

void TopoEditorView::clearUndoHistory()
{
    undoStack_.clear();
    redoStack_.clear();
    emit undoRedoAvailabilityChanged();
}

void TopoEditorView::undo()
{
    if (undoStack_.isEmpty())
        return;
    MapSnapshot cur;
    cur.topo = topo_;
    cur.regions = regions_;
    redoStack_.push_back(std::move(cur));

    MapSnapshot prev = std::move(undoStack_.last());
    undoStack_.pop_back();
    topo_ = std::move(prev.topo);
    regions_ = std::move(prev.regions);

    edgePickA_ = -1;
    polyDraft_.clear();
    if (draftItem_) {
        scene()->removeItem(draftItem_);
        delete draftItem_;
        draftItem_ = nullptr;
    }
    rebuildScene();
    emit undoRedoAvailabilityChanged();
    emit useLlaCoordinatesChanged();
    emit operationLogged(tr("撤销"));
}

void TopoEditorView::redo()
{
    if (redoStack_.isEmpty())
        return;
    MapSnapshot cur;
    cur.topo = topo_;
    cur.regions = regions_;
    undoStack_.push_back(std::move(cur));

    MapSnapshot next = std::move(redoStack_.last());
    redoStack_.pop_back();
    topo_ = std::move(next.topo);
    regions_ = std::move(next.regions);

    edgePickA_ = -1;
    polyDraft_.clear();
    if (draftItem_) {
        scene()->removeItem(draftItem_);
        delete draftItem_;
        draftItem_ = nullptr;
    }
    rebuildScene();
    emit undoRedoAvailabilityChanged();
    emit useLlaCoordinatesChanged();
    emit operationLogged(tr("重做"));
}

void TopoEditorView::newProject()
{
    clearUndoHistory();
    topo_.subMaps.clear();
    topo_.subMaps.push_back({0, std::string("default")});
    topo_.nodes.clear();
    topo_.edges.clear();
    topo_.useLlaCoordinates = false;
    topo_.refLlaValid = false;
    topo_.refLatDeg = topo_.refLonDeg = topo_.refAltM = 0.0;
    regions_.clear();
    path_.clear();
    pgm_.reset();
    yaml_ = RosMapYaml{};
    mask_.clear();
    undoStackRaster_.clear();
    redoStackRaster_.clear();
    activeStroke_.clear();
    touchedPgm_.clear();
    touchedMask_.clear();
    edgePickA_ = -1;
    polyDraft_.clear();
    if (draftItem_) {
        scene()->removeItem(draftItem_);
        delete draftItem_;
        draftItem_ = nullptr;
    }
    mapId_ = -1;
    rebuildScene();
    emit useLlaCoordinatesChanged();
}

void TopoEditorView::rebuildScene()
{
    scene()->clear();
    draftItem_ = nullptr;
    rasterDraftItem_ = nullptr;
    rasterCursorCircle_ = nullptr;
    rasterPixmapItem_ = nullptr;
    maskPixmapItem_ = nullptr;
    liveMapItem_ = nullptr;
    liveRobotItem_ = nullptr;
    liveRobotHeading_ = nullptr;
    liveOriginX_ = nullptr;
    liveOriginY_ = nullptr;
    edgePreviewLine_ = nullptr;
    rasterPreviewItem_ = nullptr;
    measureClearTimer_.stop();
    measureDragging_ = false;
    measureLine_ = nullptr;
    measureText_ = nullptr;

    // 固定场景范围，避免 clear() 后瞬间「无图元」导致 sceneRect/滚动条重算，视口抖一下
    const double halfScene = 2500.0 * kScale; // ±2500 m（场景坐标）
    scene()->setSceneRect(-halfScene, -halfScene, 2.0 * halfScene, 2.0 * halfScene);

    rebuildRasterItem();

    int ridx = 0;
    for (const RegionPolygon &r : regions_) {
        if (r.points.size() < 3)
            continue;
        if (mapId_ >= 0 && r.mapId != mapId_)
            continue;
        QPolygonF sc;
        for (const QPointF &p : r.points)
            sc.append(worldToScene(p));
        auto *poly = scene()->addPolygon(sc, QPen(r.keepout ? QColor(200, 60, 60) : QColor(60, 180, 80), 2),
                                         QBrush(r.keepout ? QColor(255, 0, 0, 60) : QColor(0, 255, 100, 50)));
        poly->setData(kDataKind, kindRegion());
        poly->setData(kDataId, ridx);
        poly->setZValue(-5);
        ++ridx;
    }

    QHash<int, QPointF> nodeScenePos;
    for (const auto &n : topo_.nodes) {
        if (mapId_ >= 0 && n.mapId != mapId_)
            continue;
        const QPointF c = worldToScene(QPointF(n.x, n.y));
        nodeScenePos.insert(n.id, c);
    }

    for (const auto &e : topo_.edges) {
        if (mapId_ >= 0 && e.mapId != mapId_)
            continue;
        if (!nodeScenePos.contains(e.nodeId1) || !nodeScenePos.contains(e.nodeId2))
            continue;
        const QPointF a = nodeScenePos.value(e.nodeId1);
        const QPointF b = nodeScenePos.value(e.nodeId2);
        auto *ln = new TopoEdgeLineItem(QLineF(a, b), e.id);
        QPen pe(QColor(255, 220, 80), 4);
        pe.setCosmetic(true);
        ln->setPen(pe);
        ln->setData(kDataKind, kindEdge());
        ln->setData(kDataId, e.id);
        ln->setZValue(0);
        scene()->addItem(ln);
    }

    const double nr = effectiveNodeRadiusScene();
    const double nodePenW = std::clamp(2.2 / sceneToViewportScale(), 0.6, 8.0);
    for (const auto &n : topo_.nodes) {
        if (mapId_ >= 0 && n.mapId != mapId_)
            continue;
        const QPointF c = worldToScene(QPointF(n.x, n.y));
        auto *el = new TopoNodeEllipseItem(c.x() - nr, c.y() - nr, 2 * nr, 2 * nr, n.id);
        el->setPen(QPen(Qt::black, nodePenW));
        el->setBrush(QBrush(QColor(0, 220, 255)));
        el->setFlag(QGraphicsItem::ItemIsSelectable, true);
        el->setData(kDataKind, kindNode());
        el->setData(kDataId, n.id);
        el->setZValue(10);
        scene()->addItem(el);
    }
    rebuildLiveOverlay();
}

void TopoEditorView::setLiveOccupancyMap(const QImage &image, double resolution, double originX, double originY)
{
    liveMapImage_ = image;
    liveMapResolution_ = resolution;
    liveMapOriginX_ = originX;
    liveMapOriginY_ = originY;
    rebuildLiveOverlay();
}

void TopoEditorView::setLiveRobotPose(double x, double y, double yaw)
{
    liveRobotPoseValid_ = true;
    liveRobotX_ = x;
    liveRobotY_ = y;
    liveRobotYaw_ = yaw;
    rebuildLiveRobotOverlay();
}

void TopoEditorView::rebuildLiveOverlay()
{
    if (liveMapItem_) { scene()->removeItem(liveMapItem_); delete liveMapItem_; liveMapItem_ = nullptr; }
    if (liveOriginX_) { scene()->removeItem(liveOriginX_); delete liveOriginX_; liveOriginX_ = nullptr; }
    if (liveOriginY_) { scene()->removeItem(liveOriginY_); delete liveOriginY_; liveOriginY_ = nullptr; }

    if (!liveMapImage_.isNull() && liveMapResolution_ > 0.0) {
        liveMapItem_ = scene()->addPixmap(QPixmap::fromImage(liveMapImage_));
        liveMapItem_->setPos(worldToScene(QPointF(liveMapOriginX_, liveMapOriginY_ + liveMapImage_.height() * liveMapResolution_)));
        liveMapItem_->setTransform(QTransform::fromScale(liveMapResolution_ * kScale, -liveMapResolution_ * kScale));
        liveMapItem_->setZValue(-4);
        liveMapItem_->setAcceptedMouseButtons(Qt::NoButton);
        const QPointF origin = worldToScene(QPointF(liveMapOriginX_, liveMapOriginY_));
        QPen originPen(QColor(255, 190, 0), 2); originPen.setCosmetic(true);
        liveOriginX_ = scene()->addLine(origin.x() - 10, origin.y(), origin.x() + 10, origin.y(), originPen);
        liveOriginY_ = scene()->addLine(origin.x(), origin.y() - 10, origin.x(), origin.y() + 10, originPen);
        liveOriginX_->setZValue(15); liveOriginY_->setZValue(15);
        liveOriginX_->setAcceptedMouseButtons(Qt::NoButton);
        liveOriginY_->setAcceptedMouseButtons(Qt::NoButton);
    }
    rebuildLiveRobotOverlay();
}

void TopoEditorView::rebuildLiveRobotOverlay()
{
    if (liveRobotItem_) { scene()->removeItem(liveRobotItem_); delete liveRobotItem_; liveRobotItem_ = nullptr; }
    if (liveRobotHeading_) { scene()->removeItem(liveRobotHeading_); delete liveRobotHeading_; liveRobotHeading_ = nullptr; }
    if (liveRobotPoseValid_) {
        const QPointF p = worldToScene(QPointF(liveRobotX_, liveRobotY_));
        const double radius = 0.22 * kScale;
        QPen robotPen(QColor(220, 30, 30), 2); robotPen.setCosmetic(true);
        liveRobotItem_ = scene()->addEllipse(-radius, -radius, 2 * radius, 2 * radius,
                                             robotPen, QBrush(QColor(255, 70, 70, 180)));
        liveRobotItem_->setPos(p); liveRobotItem_->setZValue(25);
        liveRobotItem_->setAcceptedMouseButtons(Qt::NoButton);
        const double length = 0.55 * kScale;
        liveRobotHeading_ = scene()->addLine(0, 0, length * std::cos(liveRobotYaw_), length * std::sin(liveRobotYaw_), robotPen);
        liveRobotHeading_->setPos(p); liveRobotHeading_->setZValue(26);
        liveRobotHeading_->setAcceptedMouseButtons(Qt::NoButton);
    }
}

void TopoEditorView::updatePolyDraft()
{
    if (tool_ != Tool::KeepoutPoly && tool_ != Tool::PassablePoly) {
        if (draftItem_) {
            scene()->removeItem(draftItem_);
            delete draftItem_;
            draftItem_ = nullptr;
        }
        return;
    }
    QPainterPath path;
    if (polyDraft_.isEmpty()) {
        if (draftItem_) {
            scene()->removeItem(draftItem_);
            delete draftItem_;
            draftItem_ = nullptr;
        }
        return;
    }
    const QPointF first = worldToScene(polyDraft_.first());
    path.moveTo(first);
    for (int i = 1; i < polyDraft_.size(); ++i)
        path.lineTo(worldToScene(polyDraft_[i]));

    if (!draftItem_) {
        draftItem_ = new QGraphicsPathItem;
        draftItem_->setZValue(20);
        scene()->addItem(draftItem_);
    }
    draftItem_->setPath(path);
    const QColor col = polyIsKeepout_ ? QColor(255, 100, 100) : QColor(100, 255, 150);
    draftItem_->setPen(QPen(col, 2, Qt::DashLine));
}

bool TopoEditorView::tryNodeScenePos(int nodeId, QPointF *outScene) const
{
    if (!outScene)
        return false;
    for (const auto &n : topo_.nodes) {
        if (n.id != nodeId)
            continue;
        if (mapId_ >= 0 && n.mapId != mapId_)
            return false;
        *outScene = worldToScene(QPointF(n.x, n.y));
        return true;
    }
    return false;
}

bool TopoEditorView::tryEdgeSceneRect(int edgeId, QRectF *outRect) const
{
    if (!outRect)
        return false;
    const TopoMap::Edge *ep = nullptr;
    for (const auto &e : topo_.edges) {
        if (e.id == edgeId) {
            ep = &e;
            break;
        }
    }
    if (!ep)
        return false;
    if (mapId_ >= 0 && ep->mapId != mapId_)
        return false;
    QPointF a, b;
    if (!tryNodeScenePos(ep->nodeId1, &a) || !tryNodeScenePos(ep->nodeId2, &b))
        return false;
    QRectF r(a, b);
    r = r.normalized();
    constexpr double pad = 100.0;
    r.adjust(-pad, -pad, pad, pad);
    constexpr double minSide = 180.0;
    if (r.width() < minSide) {
        const double cx = r.center().x();
        r.setLeft(cx - minSide * 0.5);
        r.setRight(cx + minSide * 0.5);
    }
    if (r.height() < minSide) {
        const double cy = r.center().y();
        r.setTop(cy - minSide * 0.5);
        r.setBottom(cy + minSide * 0.5);
    }
    *outRect = r;
    return true;
}

bool TopoEditorView::focusViewOnNodeId(int nodeId)
{
    QPointF c;
    if (!tryNodeScenePos(nodeId, &c))
        return false;
    constexpr double half = 140.0;
    fitInView(QRectF(c.x() - half, c.y() - half, 2 * half, 2 * half), Qt::KeepAspectRatio);
    return true;
}

bool TopoEditorView::focusViewOnEdgeId(int edgeId)
{
    QRectF r;
    if (!tryEdgeSceneRect(edgeId, &r))
        return false;
    fitInView(r, Qt::KeepAspectRatio);
    return true;
}

bool TopoEditorView::focusViewOnNodeAndEdge(int nodeId, int edgeId)
{
    QRectF united;
    bool any = false;
    QPointF nc;
    if (tryNodeScenePos(nodeId, &nc)) {
        constexpr double half = 140.0;
        united |= QRectF(nc.x() - half, nc.y() - half, 2 * half, 2 * half);
        any = true;
    }
    QRectF er;
    if (tryEdgeSceneRect(edgeId, &er)) {
        united |= er;
        any = true;
    }
    if (!any)
        return false;
    fitInView(united, Qt::KeepAspectRatio);
    return true;
}

bool TopoEditorView::stepVisibleNodeId(int fromId, int delta, int *outId) const
{
    if (!outId || delta == 0)
        return false;
    QVector<int> ids;
    ids.reserve(topo_.nodes.size());
    for (const auto &n : topo_.nodes) {
        if (mapId_ >= 0 && n.mapId != mapId_)
            continue;
        ids.append(n.id);
    }
    if (ids.isEmpty())
        return false;
    std::sort(ids.begin(), ids.end());
    int idx = -1;
    for (int i = 0; i < ids.size(); ++i) {
        if (ids[i] == fromId) {
            idx = i;
            break;
        }
    }
    if (idx < 0)
        return false;
    const int n = ids.size();
    int nidx = idx + delta;
    nidx %= n;
    if (nidx < 0)
        nidx += n;
    *outId = ids[nidx];
    return true;
}

bool TopoEditorView::stepVisibleEdgeId(int fromId, int delta, int *outId) const
{
    if (!outId || delta == 0)
        return false;
    QVector<int> ids;
    ids.reserve(topo_.edges.size());
    for (const auto &e : topo_.edges) {
        if (mapId_ >= 0 && e.mapId != mapId_)
            continue;
        QRectF unused;
        if (!tryEdgeSceneRect(e.id, &unused))
            continue;
        ids.append(e.id);
    }
    if (ids.isEmpty())
        return false;
    std::sort(ids.begin(), ids.end());
    int idx = -1;
    for (int i = 0; i < ids.size(); ++i) {
        if (ids[i] == fromId) {
            idx = i;
            break;
        }
    }
    if (idx < 0)
        return false;
    const int n = ids.size();
    int nidx = idx + delta;
    nidx %= n;
    if (nidx < 0)
        nidx += n;
    *outId = ids[nidx];
    return true;
}

void TopoEditorView::clearEdgePreview()
{
    if (edgePreviewLine_) {
        scene()->removeItem(edgePreviewLine_);
        delete edgePreviewLine_;
        edgePreviewLine_ = nullptr;
    }
}

void TopoEditorView::updateCursorHud(const QPoint &viewportPos)
{
    if (!cursorHud_ || !viewport()->rect().contains(viewportPos)) {
        if (cursorHud_)
            cursorHud_->hide();
        return;
    }
    const QPointF w = sceneToWorld(mapToScene(viewportPos));
    cursorHud_->setText(tr("%1, %2 m")
                            .arg(w.x(), 0, 'f', 2)
                            .arg(w.y(), 0, 'f', 2));
    cursorHud_->adjustSize();
    const QSize sz = cursorHud_->size();
    const QRect vr = viewport()->rect();
    QPoint p = viewportPos + QPoint(10, 10);
    if (p.x() + sz.width() > vr.right())
        p.setX(viewportPos.x() - sz.width() - 8);
    if (p.y() + sz.height() > vr.bottom())
        p.setY(viewportPos.y() - sz.height() - 8);
    const int maxX = std::max(vr.left(), vr.right() - sz.width());
    const int maxY = std::max(vr.top(), vr.bottom() - sz.height());
    p.setX(std::clamp(p.x(), vr.left(), maxX));
    p.setY(std::clamp(p.y(), vr.top(), maxY));
    cursorHud_->move(p);
    cursorHud_->show();
    cursorHud_->raise();
}

void TopoEditorView::clearSpacePanState()
{
    if (viewport()->mouseGrabber() == viewport())
        viewport()->releaseMouse();
    spaceDown_ = false;
    spacePanDragging_ = false;
    viewport()->unsetCursor();
}

void TopoEditorView::updateSpacePanCursor()
{
    if (!spaceDown_) {
        viewport()->unsetCursor();
        return;
    }
    viewport()->setCursor(spacePanDragging_ ? Qt::ClosedHandCursor : Qt::OpenHandCursor);
}

void TopoEditorView::keyPressEvent(QKeyEvent *event)
{
    if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
        spaceDown_ = true;
        updateSpacePanCursor();
        event->accept();
        return;
    }
    QGraphicsView::keyPressEvent(event);
}

void TopoEditorView::keyReleaseEvent(QKeyEvent *event)
{
    if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
        spaceDown_ = false;
        spacePanDragging_ = false;
        if (viewport()->mouseGrabber() == viewport())
            viewport()->releaseMouse();
        viewport()->unsetCursor();
        event->accept();
        return;
    }
    QGraphicsView::keyReleaseEvent(event);
}

void TopoEditorView::focusOutEvent(QFocusEvent *event)
{
    clearSpacePanState();
    QGraphicsView::focusOutEvent(event);
}

void TopoEditorView::enterEvent(QEvent *event)
{
    QGraphicsView::enterEvent(event);
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
    if (spaceDown_)
        updateSpacePanCursor();
}

void TopoEditorView::leaveEvent(QEvent *event)
{
    if (cursorHud_)
        cursorHud_->hide();
    clearRasterCursorCircle();
    QGraphicsView::leaveEvent(event);
}

void TopoEditorView::clearMeasureOverlay()
{
    measureClearTimer_.stop();
    measureDragging_ = false;
    if (measureLine_) {
        if (measureLine_->scene())
            scene()->removeItem(measureLine_);
        delete measureLine_;
        measureLine_ = nullptr;
    }
    if (measureText_) {
        if (measureText_->scene())
            scene()->removeItem(measureText_);
        delete measureText_;
        measureText_ = nullptr;
    }
}

void TopoEditorView::updateMeasureVisual(const QPointF &sceneA, const QPointF &sceneB)
{
    if (!measureLine_) {
        measureLine_ = new QGraphicsLineItem;
        QPen p(QColor(0, 55, 130), 3);
        p.setCosmetic(true);
        measureLine_->setPen(p);
        measureLine_->setZValue(30);
        scene()->addItem(measureLine_);
    }
    measureLine_->setLine(QLineF(sceneA, sceneB));

    const QPointF w0 = sceneToWorld(sceneA);
    const QPointF w1 = sceneToWorld(sceneB);
    const double m = std::hypot(w1.x() - w0.x(), w1.y() - w0.y());

    if (!measureText_) {
        measureText_ = new QGraphicsTextItem;
        measureText_->setDefaultTextColor(QColor(0, 35, 85));
        measureText_->setFlag(QGraphicsItem::ItemIgnoresTransformations);
        QFont f = measureText_->font();
        f.setPointSize(11);
        f.setBold(true);
        measureText_->setFont(f);
        measureText_->setZValue(31);
        scene()->addItem(measureText_);
    }
    measureText_->setPlainText(tr("%1 m").arg(m, 0, 'f', 3));
    measureText_->setPos(sceneB + QPointF(10, 10));
}

void TopoEditorView::updateEdgePreview(const QPointF &cursorScene)
{
    if (edgePickA_ < 0)
        return;
    QPointF origin;
    if (!tryNodeScenePos(edgePickA_, &origin)) {
        clearEdgePreview();
        edgePickA_ = -1;
        return;
    }
    if (!edgePreviewLine_) {
        edgePreviewLine_ = new QGraphicsLineItem;
        QPen p(QColor(255, 220, 80, 220));
        p.setStyle(Qt::DashLine);
        p.setWidthF(4);
        p.setCosmetic(true);
        edgePreviewLine_->setPen(p);
        edgePreviewLine_->setZValue(15);
        scene()->addItem(edgePreviewLine_);
    }
    edgePreviewLine_->setLine(QLineF(origin, cursorScene));
}

void TopoEditorView::finishPolygon()
{
    if ((tool_ != Tool::KeepoutPoly && tool_ != Tool::PassablePoly) || polyDraft_.size() < 3)
        return;
    recordUndoCheckpoint();
    RegionPolygon r;
    r.id = nextRegionId();
    r.mapId = mapId_ >= 0 ? mapId_ : 0;
    r.keepout = polyIsKeepout_;
    r.points = polyDraft_;
    regions_.append(r);
    polyDraft_.clear();
    if (draftItem_) {
        scene()->removeItem(draftItem_);
        delete draftItem_;
        draftItem_ = nullptr;
    }
    rebuildScene();
    emit operationLogged(tr("添加%1，ID %2（%3 个顶点）")
                             .arg(r.keepout ? tr("禁区") : tr("可行区"))
                             .arg(r.id)
                             .arg(r.points.size()));
}

void TopoEditorView::deleteSelection()
{
    if (tool_ != Tool::Select)
        return;
    const QList<QGraphicsItem *> sel = scene()->selectedItems();
    if (sel.isEmpty())
        return;

    recordUndoCheckpoint();

    QSet<int> delNodes;
    QSet<int> delEdges;
    QSet<int> delRegIdx;

    for (QGraphicsItem *it : sel) {
        const QString k = it->data(kDataKind).toString();
        if (k == kindNode())
            delNodes.insert(it->data(kDataId).toInt());
        else if (k == kindEdge())
            delEdges.insert(it->data(kDataId).toInt());
        else if (k == kindRegion())
            delRegIdx.insert(it->data(kDataId).toInt());
    }

    if (!delNodes.isEmpty()) {
        topo_.nodes.erase(std::remove_if(topo_.nodes.begin(), topo_.nodes.end(),
                                         [&](const TopoMap::Node &n) { return delNodes.contains(n.id); }),
                          topo_.nodes.end());
        topo_.edges.erase(std::remove_if(topo_.edges.begin(), topo_.edges.end(),
                                         [&](const TopoMap::Edge &e) {
                                             return delNodes.contains(e.nodeId1) || delNodes.contains(e.nodeId2);
                                         }),
                          topo_.edges.end());
    }
    if (!delEdges.isEmpty()) {
        topo_.edges.erase(std::remove_if(topo_.edges.begin(), topo_.edges.end(),
                                         [&](const TopoMap::Edge &e) { return delEdges.contains(e.id); }),
                          topo_.edges.end());
    }
    if (!delRegIdx.isEmpty()) {
        QVector<RegionPolygon> kept;
        for (int i = 0; i < regions_.size(); ++i) {
            if (!delRegIdx.contains(i))
                kept.append(regions_[i]);
        }
        regions_ = kept;
    }

    rebuildScene();
    emit operationLogged(tr("删除选中：节点 %1 个，边 %2 个，区域 %3 个")
                             .arg(delNodes.size())
                             .arg(delEdges.size())
                             .arg(delRegIdx.size()));
}

void TopoEditorView::mousePressEvent(QMouseEvent *event)
{
    updateCursorHud(event->pos());

    if (spaceDown_ && event->button() == Qt::LeftButton) {
        spacePanDragging_ = true;
        spacePanLastPos_ = event->pos();
        viewport()->grabMouse();
        updateSpacePanCursor();
        event->accept();
        return;
    }

    const QPointF sp = mapToScene(event->pos());

    if (tool_ == Tool::Select && event->button() == Qt::RightButton) {
        if (QGraphicsItem *hit = topoHitItemAt(sp)) {
            showSelectContextMenu(event->pos(), hit);
            event->accept();
            return;
        }
    }

    if (tool_ == Tool::Measure) {
        if (event->button() == Qt::RightButton) {
            clearMeasureOverlay();
            event->accept();
            return;
        }
        if (event->button() == Qt::LeftButton) {
            clearMeasureOverlay();
            measureDragging_ = true;
            measureAnchorScene_ = sp;
            updateMeasureVisual(sp, sp);
            event->accept();
            return;
        }
    }

    if (tool_ == Tool::KeepoutPoly || tool_ == Tool::PassablePoly) {
        if (event->button() == Qt::RightButton) {
            if (!polyDraft_.isEmpty()) {
                polyDraft_.removeLast();
                updatePolyDraft();
            }
            event->accept();
            return;
        }
        if (event->button() == Qt::MiddleButton) {
            finishPolygon();
            event->accept();
            return;
        }
    }

    // ---- 栅格编辑工具 ----
    if (tool_ == Tool::RasterPaint || tool_ == Tool::RasterErase ||
        tool_ == Tool::RasterUnscan || tool_ == Tool::RasterMask) {
        if (!pgm_) {
            event->accept();
            return;
        }
        const QPointF w = sceneToWorld(sp);

        if (event->button() == Qt::LeftButton) {
            switch (rasterShape_) {
            case RasterShape::Point:
                beginRasterStroke();
                applyRasterBrushAtCanvas(sp);
                finishRasterStroke();
                break;
            case RasterShape::Line:
                rasterDragging_ = true;
                rasterLineStart_ = w;
                rasterPreviewA_ = w;
                rasterPreviewB_ = w;
                break;
            case RasterShape::Rect:
                rasterDragging_ = true;
                rasterLineStart_ = w;
                rasterPreviewA_ = w;
                rasterPreviewB_ = w;
                break;
            case RasterShape::Polygon:
                rasterPolyDraft_.append(w);
                break;
            }
            event->accept();
            return;
        }

        if (event->button() == Qt::RightButton) {
            if (rasterShape_ == RasterShape::Polygon) {
                if (!rasterPolyDraft_.isEmpty()) {
                    rasterPolyDraft_.removeLast();
                    rebuildRasterCaches();
                    rebuildRasterItem();
                }
            } else {
                if (rasterPreviewItem_) {
                    scene()->removeItem(rasterPreviewItem_);
                    delete rasterPreviewItem_;
                    rasterPreviewItem_ = nullptr;
                }
            }
            event->accept();
            return;
        }

        if (event->button() == Qt::MiddleButton) {
            if (rasterShape_ == RasterShape::Polygon && rasterPolyDraft_.size() >= 3) {
                commitRasterPolygon();
            }
            event->accept();
            return;
        }
    }

    // 添加边时右键取消选中的第一个节点
    if (tool_ == Tool::AddEdge && event->button() == Qt::RightButton && edgePickA_ >= 0) {
        edgePickA_ = -1;
        clearEdgePreview();
        event->accept();
        return;
    }

    if (event->button() == Qt::LeftButton) {
        if (tool_ == Tool::AddNode) {
            if (topo_.useLlaCoordinates && !topo_.refLlaValid) {
                QMessageBox::information(this, tr("添加节点"),
                                         tr("请先在右侧「地图配置」中选择「经纬度坐标系」并填写原点。"));
                event->accept();
                return;
            }
            const QPointF w = sceneToWorld(sp);
            recordUndoCheckpoint();
            TopoMap::Node n;
            n.id = nextNodeId();
            n.type = TopoMap::NodeType::Waypoint;
            n.mapId = mapId_ >= 0 ? mapId_ : 0;
            n.x = static_cast<float>(w.x());
            n.y = static_cast<float>(w.y());
            n.z = 0.f;
            topo_.nodes.push_back(n);
            rebuildScene();
            emit operationLogged(tr("添加节点，ID %1").arg(n.id));
            event->accept();
            return;
        }
        if (tool_ == Tool::AddEdge) {
            QGraphicsItem *hit = nodeItemAt(sp);
            const int nid = nodeIdFromItem(hit);
            if (nid < 0) {
                event->accept();
                return;
            }
            if (edgePickA_ < 0) {
                edgePickA_ = nid;
                updateEdgePreview(sp);
            } else if (edgePickA_ != nid) {
                recordUndoCheckpoint();
                int emap = mapId_ >= 0 ? mapId_ : 0;
                for (const auto &nn : topo_.nodes) {
                    if (nn.id == edgePickA_) {
                        emap = nn.mapId;
                        break;
                    }
                }
                TopoMap::Edge e;
                e.id = nextEdgeId();
                e.type = TopoMap::EdgeType::Bidirectional;
                e.mapId = emap;
                e.nodeId1 = edgePickA_;
                e.nodeId2 = nid;
                e.obt = 0;
                topo_.edgeCost(e);
                topo_.edges.push_back(e);
                edgePickA_ = -1;
                rebuildScene();
                emit operationLogged(tr("添加边，ID %1（端点 %2 — %3）").arg(e.id).arg(e.nodeId1).arg(e.nodeId2));
            }
            event->accept();
            return;
        }
        if (tool_ == Tool::KeepoutPoly || tool_ == Tool::PassablePoly) {
            polyIsKeepout_ = (tool_ == Tool::KeepoutPoly);
            polyDraft_.append(sceneToWorld(sp));
            updatePolyDraft();
            event->accept();
            return;
        }
    }

    QGraphicsView::mousePressEvent(event);
}

void TopoEditorView::mouseMoveEvent(QMouseEvent *event)
{
    updateCursorHud(event->pos());

    if (spacePanDragging_) {
        const QPoint d = event->pos() - spacePanLastPos_;
        spacePanLastPos_ = event->pos();
        if (QScrollBar *h = horizontalScrollBar())
            h->setValue(h->value() - d.x());
        if (QScrollBar *v = verticalScrollBar())
            v->setValue(v->value() - d.y());
        event->accept();
        return;
    }

    if (tool_ == Tool::Measure && measureDragging_) {
        updateMeasureVisual(measureAnchorScene_, mapToScene(event->pos()));
        event->accept();
        return;
    }

    if (tool_ == Tool::AddEdge && edgePickA_ >= 0)
        updateEdgePreview(mapToScene(event->pos()));

    // ---- 栅格编辑鼠标移动 ----
    if (tool_ == Tool::RasterPaint || tool_ == Tool::RasterErase ||
        tool_ == Tool::RasterUnscan || tool_ == Tool::RasterMask) {
        const QPointF sp = mapToScene(event->pos());
        const QPointF w = sceneToWorld(sp);
        updateRasterCursorCircle(w);

        if (rasterDragging_ && rasterShape_ == RasterShape::Line) {
            rasterPreviewB_ = w;
            const QPointF sa = worldToScene(rasterPreviewA_);
            const QPointF sb = worldToScene(rasterPreviewB_);
            QPainterPath pp;
            pp.moveTo(sa);
            pp.lineTo(sb);
            if (!rasterPreviewItem_) {
                rasterPreviewItem_ = new QGraphicsPathItem;
                QPen p(QColor(255, 180, 0), 2);
                p.setCosmetic(true);
                p.setStyle(Qt::DashLine);
                rasterPreviewItem_->setPen(p);
                rasterPreviewItem_->setZValue(35);
                scene()->addItem(rasterPreviewItem_);
            }
            rasterPreviewItem_->setPath(pp);
        }

        if (rasterDragging_ && rasterShape_ == RasterShape::Rect) {
            rasterPreviewB_ = w;
            const QPointF a = worldToScene(rasterPreviewA_);
            const QPointF b = worldToScene(w);
            const QRectF r(a, b);
            QPainterPath pp;
            pp.addRect(r.normalized());
            if (!rasterPreviewItem_) {
                rasterPreviewItem_ = new QGraphicsPathItem;
                QPen p(QColor(255, 180, 0), 2);
                p.setCosmetic(true);
                p.setStyle(Qt::DashLine);
                rasterPreviewItem_->setPen(p);
                rasterPreviewItem_->setZValue(35);
                scene()->addItem(rasterPreviewItem_);
            }
            rasterPreviewItem_->setPath(pp);
        }
    }

    // 非栅格工具时清除圆圈
    if (!(tool_ == Tool::RasterPaint || tool_ == Tool::RasterErase ||
          tool_ == Tool::RasterUnscan || tool_ == Tool::RasterMask)) {
        clearRasterCursorCircle();
    }

    // 多边形草稿预览（已有顶点 + 橡皮筋到光标 + 闭合边预览）
    if ((tool_ == Tool::RasterPaint || tool_ == Tool::RasterErase ||
         tool_ == Tool::RasterUnscan || tool_ == Tool::RasterMask) &&
        rasterShape_ == RasterShape::Polygon &&
        !rasterPolyDraft_.isEmpty()) {
        const QPointF sp = mapToScene(event->pos());
        QPainterPath pp;
        const QPointF firstSc = worldToScene(rasterPolyDraft_.first());
        pp.moveTo(firstSc);
        for (int i = 1; i < rasterPolyDraft_.size(); ++i)
            pp.lineTo(worldToScene(rasterPolyDraft_[i]));
        // 橡皮筋：最后一个顶点 → 当前鼠标位置
        pp.lineTo(sp);
        // 闭合边预览（≥2个顶点时显示）
        if (rasterPolyDraft_.size() >= 2)
            pp.lineTo(firstSc);
        if (!rasterDraftItem_) {
            rasterDraftItem_ = new QGraphicsPathItem;
            rasterDraftItem_->setPen(QPen(QColor(255, 180, 0), 2, Qt::DashLine));
            rasterDraftItem_->setZValue(36);
            scene()->addItem(rasterDraftItem_);
        }
        rasterDraftItem_->setPath(pp);
    } else if (rasterDraftItem_) {
        scene()->removeItem(rasterDraftItem_);
        delete rasterDraftItem_;
        rasterDraftItem_ = nullptr;
    }

    if ((tool_ == Tool::KeepoutPoly || tool_ == Tool::PassablePoly) && !polyDraft_.isEmpty() && draftItem_) {
        QPainterPath path;
        const QPointF first = worldToScene(polyDraft_.first());
        path.moveTo(first);
        for (int i = 1; i < polyDraft_.size(); ++i)
            path.lineTo(worldToScene(polyDraft_[i]));
        path.lineTo(mapToScene(event->pos()));
        draftItem_->setPath(path);
    }
    QGraphicsView::mouseMoveEvent(event);
}

void TopoEditorView::mouseReleaseEvent(QMouseEvent *event)
{
    updateCursorHud(event->pos());
    if (spacePanDragging_ && event->button() == Qt::LeftButton) {
        spacePanDragging_ = false;
        if (viewport()->mouseGrabber() == viewport())
            viewport()->releaseMouse();
        updateSpacePanCursor();
        event->accept();
        return;
    }
    if (tool_ == Tool::Measure && event->button() == Qt::LeftButton && measureDragging_) {
        measureDragging_ = false;
        updateMeasureVisual(measureAnchorScene_, mapToScene(event->pos()));
        measureClearTimer_.start(5000);
        event->accept();
        return;
    }

    // ---- 栅格编辑释放 ----
    if (tool_ == Tool::RasterPaint || tool_ == Tool::RasterErase ||
        tool_ == Tool::RasterUnscan || tool_ == Tool::RasterMask) {
        if (event->button() == Qt::LeftButton) {
            if (rasterShape_ == RasterShape::Line || rasterShape_ == RasterShape::Rect) {
                rasterDragging_ = false;
                const QPointF w = sceneToWorld(mapToScene(event->pos()));
                if (rasterPreviewItem_) {
                    scene()->removeItem(rasterPreviewItem_);
                    delete rasterPreviewItem_;
                    rasterPreviewItem_ = nullptr;
                }
                beginRasterStroke();
                if (rasterShape_ == RasterShape::Line)
                    commitRasterLine(rasterPreviewA_, w);
                else
                    commitRasterRect(rasterPreviewA_, w);
                finishRasterStroke();
            }
            event->accept();
            return;
        }
    }

    QGraphicsView::mouseReleaseEvent(event);
}

void TopoEditorView::wheelEvent(QWheelEvent *event)
{
    constexpr double kFactor = 1.15;
    if (event->angleDelta().y() > 0)
        scale(kFactor, kFactor);
    else
        scale(1.0 / kFactor, 1.0 / kFactor);
    updateTopoNodeVisualScale();
    event->accept();
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

bool TopoEditorView::loadProject(const QString &path, QString *err)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        if (err)
            *err = tr("无法打开文件");
        return false;
    }
    const QString full = QString::fromUtf8(f.readAll());
    QString topoBody;
    QVector<RegionPolygon> regs;
    QString e2;
    if (!splitTopoProjectText(full, &topoBody, &regs, &e2)) {
        if (err)
            *err = e2;
        return false;
    }
    if (!topo_.loadTopoMapFromString(topoBody.toStdString())) {
        if (err)
            *err = tr("路网拓扑解析失败");
        return false;
    }
    regions_ = regs;
    path_ = path;
    edgePickA_ = -1;
    polyDraft_.clear();
    clearUndoHistory();
    rebuildScene();
    emit useLlaCoordinatesChanged();
    emit operationLogged(tr("打开工程：%1").arg(path));
    return true;
}

void TopoEditorView::setUseLlaCoordinates(bool on)
{
    if (topo_.useLlaCoordinates == on)
        return;
    topo_.useLlaCoordinates = on;
    emit useLlaCoordinatesChanged();
}

bool TopoEditorView::saveProject(const QString &path, QString *err)
{
    const std::string topoTxt = topo_.serializeTopoText();
    QString body = QString::fromStdString(topoTxt);
    body += serializeRegionSections(regions_);
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly)) {
        if (err)
            *err = tr("无法写入文件");
        return false;
    }
    f.write(body.toUtf8());
    path_ = path;
    emit operationLogged(tr("保存工程：%1").arg(path));
    return true;
}

bool TopoEditorView::tryRosSetupBashPrefix(QString *outPrefix, QString *errOut) const
{
    static const QString kHumble = QStringLiteral("/opt/ros/humble/setup.sh");
    static const QString kFoxy = QStringLiteral("/opt/ros/foxy/setup.sh");
    if (QFile::exists(kHumble)) {
        *outPrefix = QStringLiteral("source \"") + kHumble + QStringLiteral("\" && ");
        return true;
    }
    if (QFile::exists(kFoxy)) {
        *outPrefix = QStringLiteral("source \"") + kFoxy + QStringLiteral("\" && ");
        return true;
    }
    if (errOut) {
        *errOut = tr("未找到 ROS 安装脚本，无法调用 ros2：\n%1\n%2")
                      .arg(kHumble, kFoxy);
    }
    return false;
}

void TopoEditorView::publishGoalPoseMapFrame(double eastM, double northM, double upM)
{
    emit mapGoalRequested(eastM, northM, upM);
}

bool TopoEditorView::tryResolveNodeWgs84Lla(int nodeId, double *latDeg, double *lonDeg, double *altM) const
{
    if (!latDeg || !lonDeg || !altM)
        return false;
    const TopoMap::Node *np = nullptr;
    for (const auto &n : topo_.nodes) {
        if (n.id == nodeId) {
            np = &n;
            break;
        }
    }
    if (!np)
        return false;
    if (std::isfinite(np->latDeg) && std::isfinite(np->lonDeg) && std::isfinite(np->altM)) {
        *latDeg = np->latDeg;
        *lonDeg = np->lonDeg;
        *altM = np->altM;
        return true;
    }
    if (!topo_.refLlaValid)
        return false;
    TopoMap::enuToLla(static_cast<double>(np->x), static_cast<double>(np->y), static_cast<double>(np->z),
                      topo_.refLatDeg, topo_.refLonDeg, topo_.refAltM, latDeg, lonDeg, altM);
    return std::isfinite(*latDeg) && std::isfinite(*lonDeg) && std::isfinite(*altM);
}

void TopoEditorView::publishGpGoalNavSatFix(double latDeg, double lonDeg, double altM)
{
    emit gpsGoalRequested(latDeg, lonDeg, altM);
}

void TopoEditorView::showSelectContextMenu(const QPoint &viewportPos, QGraphicsItem *hit)
{
    if (!hit)
        return;
    const QString k = hit->data(kDataKind).toString();

    QMenu menu(this);
    QAction *actEdit = menu.addAction(tr("编辑…"));
    QAction *actNav = nullptr;
    if (k == kindNode()) {
        const int nid = hit->data(kDataId).toInt();
        for (const auto &n : topo_.nodes) {
            if (n.id == nid) {
                actNav = menu.addAction(tr("导航到点（ROS2）"));
                break;
            }
        }
    }
    QAction *actDel = menu.addAction(tr("删除"));
    QAction *chosen = menu.exec(viewport()->mapToGlobal(viewportPos));
    if (!chosen)
        return;
    if (chosen == actDel) {
        if (k == kindNode())
            deleteTopoNodeId(hit->data(kDataId).toInt());
        else if (k == kindEdge())
            deleteTopoEdgeId(hit->data(kDataId).toInt());
        return;
    }
    if (actNav && chosen == actNav) {
        const int nid = hit->data(kDataId).toInt();
        for (const auto &n : topo_.nodes) {
            if (n.id != nid)
                continue;
            if (topo_.useLlaCoordinates) {
                double la = 0, lo = 0, al = 0;
                if (tryResolveNodeWgs84Lla(nid, &la, &lo, &al))
                    publishGpGoalNavSatFix(la, lo, al);
                else
                    QMessageBox::information(
                        this, tr("导航到点"),
                        tr("当前为经纬度工作流，但无法得到该点的 WGS84（请设置参考原点或节点经纬高）。\n"
                           "未发送 ROS 指令。"));
            } else {
                publishGoalPoseMapFrame(static_cast<double>(n.x), static_cast<double>(n.y),
                                        static_cast<double>(n.z));
            }
            break;
        }
        return;
    }
    if (chosen == actEdit) {
        if (k == kindNode())
            openEditNodeDialog(hit->data(kDataId).toInt());
        else if (k == kindEdge())
            openEditEdgeDialog(hit->data(kDataId).toInt());
    }
}

void TopoEditorView::deleteTopoNodeId(int id)
{
    recordUndoCheckpoint();
    topo_.nodes.erase(std::remove_if(topo_.nodes.begin(), topo_.nodes.end(),
                                     [id](const TopoMap::Node &n) { return n.id == id; }),
                      topo_.nodes.end());
    topo_.edges.erase(std::remove_if(topo_.edges.begin(), topo_.edges.end(),
                                     [id](const TopoMap::Edge &e) { return e.nodeId1 == id || e.nodeId2 == id; }),
                          topo_.edges.end());
    rebuildScene();
    emit operationLogged(tr("删除节点，ID %1").arg(id));
}

void TopoEditorView::deleteTopoEdgeId(int edgeId)
{
    recordUndoCheckpoint();
    topo_.edges.erase(std::remove_if(topo_.edges.begin(), topo_.edges.end(),
                                     [edgeId](const TopoMap::Edge &e) { return e.id == edgeId; }),
                          topo_.edges.end());
    rebuildScene();
    emit operationLogged(tr("删除边，ID %1").arg(edgeId));
}

void TopoEditorView::activateLlaModeWithOrigin(double latDeg, double lonDeg, double altM)
{
    recordUndoCheckpoint();
    topo_.useLlaCoordinates = true;
    topo_.refLlaValid = true;
    topo_.refLatDeg = latDeg;
    topo_.refLonDeg = lonDeg;
    topo_.refAltM = altM;
    for (auto &n : topo_.nodes) {
        if (std::isfinite(n.latDeg) && std::isfinite(n.lonDeg) && std::isfinite(n.altM))
            topo_.applyEnuFromLla(n);
    }
    for (auto &e : topo_.edges)
        topo_.edgeCost(e);
    rebuildScene();
    emit useLlaCoordinatesChanged();
    emit operationLogged(tr("启用经纬度模式并设置 WGS84 原点"));
}

void TopoEditorView::resumeLlaModeWithStoredRef()
{
    if (!topo_.refLlaValid)
        return;
    recordUndoCheckpoint();
    topo_.useLlaCoordinates = true;
    for (auto &n : topo_.nodes) {
        if (std::isfinite(n.latDeg) && std::isfinite(n.lonDeg) && std::isfinite(n.altM))
            topo_.applyEnuFromLla(n);
    }
    for (auto &e : topo_.edges)
        topo_.edgeCost(e);
    rebuildScene();
    emit useLlaCoordinatesChanged();
    emit operationLogged(tr("恢复经纬度模式"));
}

void TopoEditorView::commitReferenceAndRecomputeNodes(double latDeg, double lonDeg, double altM)
{
    if (!topo_.useLlaCoordinates)
        return;
    if (topo_.refLlaValid && std::abs(topo_.refLatDeg - latDeg) < 1e-14 && std::abs(topo_.refLonDeg - lonDeg) < 1e-14
        && std::abs(topo_.refAltM - altM) < 1e-9)
        return;
    recordUndoCheckpoint();
    topo_.refLlaValid = true;
    topo_.refLatDeg = latDeg;
    topo_.refLonDeg = lonDeg;
    topo_.refAltM = altM;
    for (auto &n : topo_.nodes) {
        if (std::isfinite(n.latDeg) && std::isfinite(n.lonDeg) && std::isfinite(n.altM))
            topo_.applyEnuFromLla(n);
    }
    for (auto &e : topo_.edges)
        topo_.edgeCost(e);
    rebuildScene();
    emit operationLogged(tr("更新原点并重算节点坐标"));
}

void TopoEditorView::openEditNodeDialog(int nodeId)
{
    TopoMap::Node *np = nullptr;
    for (auto &n : topo_.nodes) {
        if (n.id == nodeId) {
            np = &n;
            break;
        }
    }
    if (!np)
        return;

    QDialog dlg(this);
    dlg.setWindowTitle(tr("编辑节点"));

    auto *idSpin = new QSpinBox(&dlg);
    idSpin->setRange(-999999, 999999);
    idSpin->setValue(np->id);

    auto *typeCombo = new QComboBox(&dlg);
    typeCombo->addItem(tr("路点 (Waypoint)"), static_cast<int>(TopoMap::NodeType::Waypoint));
    typeCombo->addItem(tr("电梯 (Elevator)"), static_cast<int>(TopoMap::NodeType::Elevator));
    typeCombo->addItem(tr("楼梯 (Stair)"), static_cast<int>(TopoMap::NodeType::Stair));
    typeCombo->addItem(tr("入口 (Entrance)"), static_cast<int>(TopoMap::NodeType::Entrance));
    const int tval = static_cast<int>(np->type);
    for (int i = 0; i < typeCombo->count(); ++i) {
        if (typeCombo->itemData(i).toInt() == tval) {
            typeCombo->setCurrentIndex(i);
            break;
        }
    }

    auto *mapSpin = new QSpinBox(&dlg);
    mapSpin->setRange(-9999, 9999);
    mapSpin->setValue(np->mapId);

    QDoubleSpinBox *sx = nullptr;
    QDoubleSpinBox *sy = nullptr;
    QDoubleSpinBox *sz = nullptr;
    QDoubleSpinBox *sLon = nullptr;
    QDoubleSpinBox *sLat = nullptr;
    QDoubleSpinBox *sAlt = nullptr;
    QComboBox *coordModeCombo = nullptr;

    auto *form = new QFormLayout;
    form->addRow(tr("ID:"), idSpin);
    form->addRow(tr("类型:"), typeCombo);
    form->addRow(tr("地图:"), mapSpin);

    if (topo_.useLlaCoordinates) {
        coordModeCombo = new QComboBox(&dlg);
        coordModeCombo->addItem(tr("局部坐标系"));
        coordModeCombo->addItem(tr("经纬度坐标系"));
        coordModeCombo->setCurrentIndex(0);
        form->addRow(tr("坐标系:"), coordModeCombo);

        sx = new QDoubleSpinBox(&dlg);
        sx->setDecimals(6);
        sx->setRange(-1e9, 1e9);
        sx->setValue(np->x);
        sy = new QDoubleSpinBox(&dlg);
        sy->setDecimals(6);
        sy->setRange(-1e9, 1e9);
        sy->setValue(np->y);
        sz = new QDoubleSpinBox(&dlg);
        sz->setDecimals(6);
        sz->setRange(-1e9, 1e9);
        sz->setValue(np->z);

        sLon = new QDoubleSpinBox(&dlg);
        sLon->setRange(-180.0, 180.0);
        sLon->setDecimals(8);
        sLat = new QDoubleSpinBox(&dlg);
        sLat->setRange(-90.0, 90.0);
        sLat->setDecimals(8);
        sAlt = new QDoubleSpinBox(&dlg);
        sAlt->setRange(-1000.0, 10000.0);
        sAlt->setDecimals(3);
        sLon->setValue(std::isfinite(np->lonDeg) ? np->lonDeg : 0.0);
        sLat->setValue(std::isfinite(np->latDeg) ? np->latDeg : 0.0);
        sAlt->setValue(std::isfinite(np->altM) ? np->altM : 0.0);

        auto *pageLocal = new QWidget(&dlg);
        auto *layLocal = new QFormLayout(pageLocal);
        layLocal->setContentsMargins(0, 0, 0, 0);
        layLocal->addRow(tr("X (m)"), sx);
        layLocal->addRow(tr("Y (m)"), sy);
        layLocal->addRow(tr("Z (m)"), sz);

        auto *pageGeo = new QWidget(&dlg);
        auto *layGeo = new QFormLayout(pageGeo);
        layGeo->setContentsMargins(0, 0, 0, 0);
        layGeo->addRow(tr("经度"), sLon);
        layGeo->addRow(tr("纬度"), sLat);
        layGeo->addRow(tr("高度"), sAlt);

        auto *stack = new QStackedWidget(&dlg);
        stack->addWidget(pageLocal);
        stack->addWidget(pageGeo);

        auto syncLocalEnuToLlaSpins = [this, sx, sy, sz, sLon, sLat, sAlt]() {
            if (!topo_.refLlaValid)
                return;
            double la, lo, al;
            TopoMap::enuToLla(sx->value(), sy->value(), sz->value(), topo_.refLatDeg, topo_.refLonDeg, topo_.refAltM,
                             &la, &lo, &al);
            QSignalBlocker bl(*sLon);
            QSignalBlocker bm(*sLat);
            QSignalBlocker bn(*sAlt);
            sLat->setValue(la);
            sLon->setValue(lo);
            sAlt->setValue(al);
        };

        QObject::connect(coordModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg,
                         [stack, syncLocalEnuToLlaSpins](int idx) {
                             stack->setCurrentIndex(idx);
                             if (idx == 0)
                                 syncLocalEnuToLlaSpins();
                         });

        auto onLocalXyzChanged = [coordModeCombo, syncLocalEnuToLlaSpins]() {
            if (coordModeCombo->currentIndex() == 0)
                syncLocalEnuToLlaSpins();
        };
        QObject::connect(sx, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, onLocalXyzChanged);
        QObject::connect(sy, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, onLocalXyzChanged);
        QObject::connect(sz, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, onLocalXyzChanged);

        if (topo_.refLlaValid)
            syncLocalEnuToLlaSpins();

        form->addRow(stack);
    } else {
        sx = new QDoubleSpinBox(&dlg);
        sx->setDecimals(6);
        sx->setRange(-1e9, 1e9);
        sx->setValue(np->x);
        sy = new QDoubleSpinBox(&dlg);
        sy->setDecimals(6);
        sy->setRange(-1e9, 1e9);
        sy->setValue(np->y);
        sz = new QDoubleSpinBox(&dlg);
        sz->setDecimals(6);
        sz->setRange(-1e9, 1e9);
        sz->setValue(np->z);
        form->addRow(tr("X (m)"), sx);
        form->addRow(tr("Y (m)"), sy);
        form->addRow(tr("Z (m)"), sz);
    }

    auto *bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    auto *vl = new QVBoxLayout(&dlg);
    vl->addLayout(form);
    vl->addWidget(bb);

    if (dlg.exec() != QDialog::Accepted)
        return;

    const int newId = idSpin->value();
    const int oldId = np->id;
    if (newId != oldId) {
        for (const auto &o : topo_.nodes) {
            if (o.id == newId && &o != np) {
                QMessageBox::warning(this, tr("编辑节点"), tr("节点 ID %1 已存在。").arg(newId));
                return;
            }
        }
    }

    const int editNodeCoordMode = (topo_.useLlaCoordinates && coordModeCombo) ? coordModeCombo->currentIndex() : 0;
    if (topo_.useLlaCoordinates && editNodeCoordMode == 1 && !topo_.refLlaValid) {
        QMessageBox::warning(this, tr("编辑节点"), tr("请先在右侧「地图配置」中设置 WGS84 原点。"));
        return;
    }

    recordUndoCheckpoint();
    if (newId != oldId) {
        for (auto &e : topo_.edges) {
            if (e.nodeId1 == oldId)
                e.nodeId1 = newId;
            if (e.nodeId2 == oldId)
                e.nodeId2 = newId;
        }
    }
    np->id = newId;
    np->type = static_cast<TopoMap::NodeType>(typeCombo->currentData().toInt());
    np->mapId = mapSpin->value();

    if (topo_.useLlaCoordinates && editNodeCoordMode == 1) {
        np->lonDeg = sLon->value();
        np->latDeg = sLat->value();
        np->altM = sAlt->value();
        topo_.applyEnuFromLla(*np);
    } else {
        np->x = static_cast<float>(sx->value());
        np->y = static_cast<float>(sy->value());
        np->z = static_cast<float>(sz->value());
        if (topo_.useLlaCoordinates && topo_.refLlaValid)
            topo_.applyLlaFromEnu(*np);
    }

    for (auto &e : topo_.edges) {
        if (e.nodeId1 == np->id || e.nodeId2 == np->id)
            topo_.edgeCost(e);
    }
    rebuildScene();
    emit operationLogged(tr("编辑节点，ID %1").arg(np->id));
}

void TopoEditorView::openEditEdgeDialog(int edgeId)
{
    TopoMap::Edge *ep = nullptr;
    for (auto &e : topo_.edges) {
        if (e.id == edgeId) {
            ep = &e;
            break;
        }
    }
    if (!ep)
        return;

    QDialog dlg(this);
    dlg.setWindowTitle(tr("编辑边"));

    auto *idSpin = new QSpinBox(&dlg);
    idSpin->setRange(-999999, 999999);
    idSpin->setValue(ep->id);

    auto *typeCombo = new QComboBox(&dlg);
    typeCombo->addItem(tr("双向"), static_cast<int>(TopoMap::EdgeType::Bidirectional));
    typeCombo->addItem(tr("单向"), static_cast<int>(TopoMap::EdgeType::Unidirectional));
    const int et = static_cast<int>(ep->type);
    for (int i = 0; i < typeCombo->count(); ++i) {
        if (typeCombo->itemData(i).toInt() == et) {
            typeCombo->setCurrentIndex(i);
            break;
        }
    }

    auto *mapSpin = new QSpinBox(&dlg);
    mapSpin->setRange(-9999, 9999);
    mapSpin->setValue(ep->mapId);

    auto *n1 = new QSpinBox(&dlg);
    n1->setRange(-999999, 999999);
    n1->setValue(ep->nodeId1);
    auto *n2 = new QSpinBox(&dlg);
    n2->setRange(-999999, 999999);
    n2->setValue(ep->nodeId2);

    auto *obtSpin = new QSpinBox(&dlg);
    obtSpin->setRange(-999999, 999999);
    obtSpin->setValue(ep->obt);

    auto *form = new QFormLayout;
    form->addRow(tr("ID:"), idSpin);
    form->addRow(tr("类型:"), typeCombo);
    form->addRow(tr("地图:"), mapSpin);
    form->addRow(tr("起点节点 ID:"), n1);
    form->addRow(tr("终点节点 ID:"), n2);
    form->addRow(tr("obt:"), obtSpin);

    auto *bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    QObject::connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    auto *vl = new QVBoxLayout(&dlg);
    vl->addLayout(form);
    vl->addWidget(bb);

    if (dlg.exec() != QDialog::Accepted)
        return;

    const int newEid = idSpin->value();
    const int oldEid = ep->id;
    if (newEid != oldEid) {
        for (const auto &o : topo_.edges) {
            if (o.id == newEid && &o != ep) {
                QMessageBox::warning(this, tr("编辑边"), tr("边 ID %1 已存在。").arg(newEid));
                return;
            }
        }
    }

    auto nodeExists = [this](int nid) {
        for (const auto &n : topo_.nodes) {
            if (n.id == nid)
                return true;
        }
        return false;
    };
    const int nid1 = n1->value();
    const int nid2 = n2->value();
    if (!nodeExists(nid1) || !nodeExists(nid2)) {
        QMessageBox::warning(this, tr("编辑边"), tr("起点或终点节点 ID 在路网中不存在。"));
        return;
    }
    if (nid1 == nid2) {
        QMessageBox::warning(this, tr("编辑边"), tr("起点与终点不能为同一节点。"));
        return;
    }

    recordUndoCheckpoint();
    ep->id = newEid;
    ep->type = static_cast<TopoMap::EdgeType>(typeCombo->currentData().toInt());
    ep->mapId = mapSpin->value();
    ep->nodeId1 = nid1;
    ep->nodeId2 = nid2;
    ep->obt = obtSpin->value();
    topo_.edgeCost(*ep);
    rebuildScene();
    emit operationLogged(tr("编辑边，ID %1").arg(ep->id));
}

// ========================================================================
//  栅格地图实现
// ========================================================================

bool TopoEditorView::hasRasterMap() const
{
    return pgm_ && pgm_->width > 0 && pgm_->height > 0;
}

bool TopoEditorView::loadRasterMap(const QString &yamlPath, QString *err)
{
    QFile fy(yamlPath);
    if (!fy.open(QIODevice::ReadOnly)) {
        if (err) *err = tr("无法打开栅格 YAML 文件");
        return false;
    }
    const QString yamlText = QString::fromUtf8(fy.readAll());
    fy.close();

    RosMapYaml parsedYaml;
    if (!parseRosMapYaml(yamlText, parsedYaml)) {
        if (err) *err = tr("栅格 YAML 解析失败");
        return false;
    }
    if (parsedYaml.image.isEmpty()) {
        if (err) *err = tr("YAML 中缺少 image 字段");
        return false;
    }

    const QDir yamlDir = QFileInfo(yamlPath).absoluteDir();
    const QString pgmPath = yamlDir.filePath(parsedYaml.image);
    QFile fp(pgmPath);
    if (!fp.open(QIODevice::ReadOnly)) {
        if (err) *err = tr("无法打开 PGM 文件: %1").arg(pgmPath);
        return false;
    }
    const QByteArray raw = fp.readAll();
    fp.close();

    PgmImage parsedPgm;
    QString perr;
    if (!parsePgm(raw, parsedPgm, &perr)) {
        if (err) *err = perr;
        return false;
    }

    yaml_ = parsedYaml;
    pgm_ = std::make_unique<PgmImage>(std::move(parsedPgm));
    mask_ = QByteArray(pgm_->pixelCount(), static_cast<char>(255));
    undoStackRaster_.clear();
    redoStackRaster_.clear();
    activeStroke_.clear();

    rebuildRasterCaches();
    rebuildScene();
    emit rasterStateChanged();
    emit operationLogged(tr("已加载栅格地图: %1 (%2x%3)")
                             .arg(yamlPath)
                             .arg(pgm_->width)
                             .arg(pgm_->height));
    return true;
}

bool TopoEditorView::saveRasterMap(const QString &yamlAbsDir, const QString &pgmFilename, QString *err)
{
    if (!pgm_)
        return false;
    const QByteArray pgmData = encodePgmP5(*pgm_);
    const QString pgmAbs = QDir(yamlAbsDir).filePath(pgmFilename);
    QFile fp(pgmAbs);
    if (!fp.open(QIODevice::WriteOnly)) {
        if (err) *err = tr("无法写入 PGM: %1").arg(pgmAbs);
        return false;
    }
    fp.write(pgmData);
    fp.close();

    const QString yamlText = serializeRosMapYaml(yaml_, pgmFilename);
    const QString yamlAbs = QDir(yamlAbsDir).filePath(QStringLiteral("map.yaml"));
    QFile fy(yamlAbs);
    if (!fy.open(QIODevice::WriteOnly)) {
        if (err) *err = tr("无法写入 YAML: %1").arg(yamlAbs);
        return false;
    }
    fy.write(yamlText.toUtf8());
    fy.close();

    emit operationLogged(tr("已保存栅格地图到: %1").arg(yamlAbsDir));
    return true;
}

bool TopoEditorView::saveMaskMap(const QString &yamlAbsDir, const QString &pgmFilename, QString *err)
{
    if (!pgm_ || mask_.size() != pgm_->pixelCount())
        return false;
    PgmImage maskPgm;
    maskPgm.width = pgm_->width;
    maskPgm.height = pgm_->height;
    maskPgm.maxval = 255;
    maskPgm.pixels.resize(static_cast<size_t>(maskPgm.pixelCount()));
    for (int i = 0; i < maskPgm.pixelCount(); ++i)
        maskPgm.pixels[static_cast<size_t>(i)] = static_cast<quint8>(mask_[i]);

    const QByteArray pgmData = encodePgmP5(maskPgm);
    const QString pgmAbs = QDir(yamlAbsDir).filePath(pgmFilename);
    QFile fp(pgmAbs);
    if (!fp.open(QIODevice::WriteOnly)) {
        if (err) *err = tr("无法写入禁区 PGM: %1").arg(pgmAbs);
        return false;
    }
    fp.write(pgmData);
    fp.close();

    RosMapYaml my = yaml_;
    my.hasNegate = false;
    const QString yt = serializeRosMapYaml(my, pgmFilename);
    const QString yamlAbs = QDir(yamlAbsDir).filePath(QStringLiteral("keepout.yaml"));
    QFile fy(yamlAbs);
    if (!fy.open(QIODevice::WriteOnly)) {
        if (err) *err = tr("无法写入禁区 YAML: %1").arg(yamlAbs);
        return false;
    }
    fy.write(yt.toUtf8());
    fy.close();

    emit operationLogged(tr("已保存禁区地图到: %1").arg(yamlAbsDir));
    return true;
}

void TopoEditorView::setShowRaster(bool on)
{
    showRaster_ = on;
    rebuildRasterItem();
}

void TopoEditorView::setShowMask(bool on)
{
    showMask_ = on;
    rebuildRasterItem();
}

void TopoEditorView::setBrushRadius(int r)
{
    brushRadius_ = std::max(1, std::min(r, 60));
}

bool TopoEditorView::canUndoRaster() const
{
    return !undoStackRaster_.isEmpty();
}

bool TopoEditorView::canRedoRaster() const
{
    return !redoStackRaster_.isEmpty();
}

int TopoEditorView::worldToPixelIdx(const QPointF &worldPt) const
{
    if (!pgm_)
        return -1;
    const double res = yaml_.resolution > 0.0 ? yaml_.resolution : 0.05;
    const double ox = yaml_.origin.size() >= 1 ? yaml_.origin[0] : 0.0;
    const double oy = yaml_.origin.size() >= 2 ? yaml_.origin[1] : 0.0;
    const int w = pgm_->width;
    const int h = pgm_->height;
    // yaw=0 简化
    const double u = worldPt.x() - ox;
    const double v = worldPt.y() - oy;
    const int col = static_cast<int>(std::floor(u / res));
    const int row = h - 1 - static_cast<int>(std::floor(v / res));
    if (col < 0 || col >= w || row < 0 || row >= h)
        return -1;
    return row * w + col;
}

QPointF TopoEditorView::pixelIdxToWorld(int idx) const
{
    if (!pgm_ || idx < 0 || idx >= pgm_->pixelCount())
        return {};
    const int w = pgm_->width;
    const int h = pgm_->height;
    const double res = yaml_.resolution > 0.0 ? yaml_.resolution : 0.05;
    const double ox = yaml_.origin.size() >= 1 ? yaml_.origin[0] : 0.0;
    const double oy = yaml_.origin.size() >= 2 ? yaml_.origin[1] : 0.0;
    const int row = idx / w;
    const int col = idx % w;
    const double u = (col + 0.5) * res;
    const double v = (h - 1 - row + 0.5) * res;
    return QPointF(ox + u, oy + v);
}

void TopoEditorView::snapNodesToGrid(double step)
{
    if (step <= 0.0 || topo_.nodes.empty())
        return;
    recordUndoCheckpoint();
    const double inv = 1.0 / step;
    for (auto &n : topo_.nodes) {
        n.x = std::round(static_cast<double>(n.x) * inv) * step;
        n.y = std::round(static_cast<double>(n.y) * inv) * step;
        if (topo_.useLlaCoordinates && topo_.refLlaValid)
            topo_.applyLlaFromEnu(n);
    }
    for (auto &e : topo_.edges)
        topo_.edgeCost(e);
    rebuildScene();
    emit operationLogged(tr("坐标规整：最小单位 %1 m，已更新 %2 个节点")
                             .arg(step, 0, 'f', 2)
                             .arg(topo_.nodes.size()));
}

void TopoEditorView::translateMapData(double dx, double dy)
{
    recordUndoCheckpoint();

    // 节点平移
    for (auto &n : topo_.nodes) {
        n.x += static_cast<float>(dx);
        n.y += static_cast<float>(dy);
        if (topo_.useLlaCoordinates && topo_.refLlaValid)
            topo_.applyLlaFromEnu(n);
    }

    // 区域多边形平移
    for (auto &r : regions_) {
        for (auto &p : r.points)
            p += QPointF(dx, dy);
    }

    // 栅格地图：平移 YAML origin
    if (pgm_) {
        if (yaml_.origin.size() >= 2) {
            yaml_.origin[0] += dx;
            yaml_.origin[1] += dy;
        }
        // YAML rawText 粗略更新
        yaml_.rawText = serializeRosMapYaml(yaml_, yaml_.image);
    }

    for (auto &e : topo_.edges)
        topo_.edgeCost(e);

    rebuildScene();
    emit operationLogged(tr("平移地图：Δx=%1 m, Δy=%2 m").arg(dx, 0, 'f', 3).arg(dy, 0, 'f', 3));
}

void TopoEditorView::rotateMapData(double cx, double cy, double angleDeg)
{
    recordUndoCheckpoint();

    const double kPi = 3.14159265358979323846;
    const double rad = angleDeg * kPi / 180.0;
    const double c = std::cos(rad);
    const double s = std::sin(rad);

    auto rotatePt = [&](QPointF p) -> QPointF {
        const double dx = p.x() - cx;
        const double dy = p.y() - cy;
        return QPointF(cx + dx * c - dy * s, cy + dx * s + dy * c);
    };

    // 节点旋转
    for (auto &n : topo_.nodes) {
        QPointF np = rotatePt(QPointF(n.x, n.y));
        n.x = static_cast<float>(np.x());
        n.y = static_cast<float>(np.y());
        if (topo_.useLlaCoordinates && topo_.refLlaValid)
            topo_.applyLlaFromEnu(n);
    }

    // 区域多边形旋转
    for (auto &r : regions_) {
        for (auto &p : r.points)
            p = rotatePt(p);
    }

    // 栅格地图旋转
    if (pgm_ && yaml_.resolution > 0.0) {
        rotatePgmAndMask(cx, cy, c, s);
    }

    for (auto &e : topo_.edges)
        topo_.edgeCost(e);

    rebuildScene();
    emit operationLogged(tr("旋转地图：角度=%1°，中心 (%2, %3)").arg(angleDeg, 0, 'f', 2).arg(cx, 0, 'f', 2).arg(cy, 0, 'f', 2));
}

void TopoEditorView::rotatePgmAndMask(double cx, double cy, double cosA, double sinA)
{
    const int oldW = pgm_->width;
    const int oldH = pgm_->height;
    const double res = yaml_.resolution;
    const double ox = yaml_.origin.size() >= 1 ? yaml_.origin[0] : 0.0;
    const double oy = yaml_.origin.size() >= 2 ? yaml_.origin[1] : 0.0;

    // 旧图四角的世界坐标
    auto worldToRotated = [&](double wx, double wy) {
        const double dx = wx - cx;
        const double dy = wy - cy;
        return QPointF(cx + dx * cosA - dy * sinA, cy + dx * sinA + dy * cosA);
    };

    QPointF corners[4] = {
        worldToRotated(ox, oy),                          // 左下
        worldToRotated(ox + oldW * res, oy),             // 右下
        worldToRotated(ox + oldW * res, oy + oldH * res), // 右上
        worldToRotated(ox, oy + oldH * res),              // 左上
    };

    double newLeft = corners[0].x(), newRight = corners[0].x();
    double newBot  = corners[0].y(), newTop  = corners[0].y();
    for (int i = 1; i < 4; ++i) {
        if (corners[i].x() < newLeft) newLeft = corners[i].x();
        if (corners[i].x() > newRight) newRight = corners[i].x();
        if (corners[i].y() < newBot)  newBot  = corners[i].y();
        if (corners[i].y() > newTop)  newTop  = corners[i].y();
    }

    const int newW = std::min(16384, static_cast<int>(std::ceil((newRight - newLeft) / res)));
    const int newH = std::min(16384, static_cast<int>(std::ceil((newTop - newBot) / res)));
    if (newW < 1 || newH < 1)
        return;

    const double newOx = newLeft;
    const double newOy = newBot;

    // 逆变换函数：新图世界坐标 → 旧图世界坐标
    const double invCos = cosA;   // cos(-a) = cos(a)
    const double invSin = -sinA;  // sin(-a) = -sin(a)

    const quint16 fillVal = static_cast<quint16>(pgm_->maxval);
    std::vector<quint16> newPixels(static_cast<size_t>(newW * newH));
    QByteArray newMask(static_cast<int>(newW) * newH, static_cast<char>(255));

    for (int nr = 0; nr < newH; ++nr) {
        for (int nc = 0; nc < newW; ++nc) {
            const double wx = newOx + (nc + 0.5) * res;
            const double wy = newOy + (nr + 0.5) * res;
            // 逆旋转到旧图世界坐标
            const double dx = wx - cx;
            const double dy = wy - cy;
            const double oldWx = cx + dx * invCos - dy * invSin;
            const double oldWy = cy + dx * invSin + dy * invCos;
            // 旧图像素索引
            const int oc = static_cast<int>((oldWx - ox) / res);
            const int or_ = static_cast<int>((oldWy - oy) / res);
            const size_t newIdx = static_cast<size_t>(nr * newW + nc);
            if (oc >= 0 && oc < oldW && or_ >= 0 && or_ < oldH) {
                const size_t oldIdx = static_cast<size_t>(or_ * oldW + oc);
                newPixels[newIdx] = pgm_->pixels[oldIdx];
                if (mask_.size() == pgm_->pixelCount())
                    newMask[static_cast<int>(newIdx)] = mask_[static_cast<int>(oldIdx)];
            } else {
                newPixels[newIdx] = fillVal;
            }
        }
    }

    pgm_->width = newW;
    pgm_->height = newH;
    pgm_->pixels = std::move(newPixels);
    mask_ = std::move(newMask);

    yaml_.origin = {newOx, newOy, yaml_.origin.size() >= 3 ? yaml_.origin[2] : 0.0};
    yaml_.rawText = serializeRosMapYaml(yaml_, yaml_.image);

    rebuildRasterCaches();
}

void TopoEditorView::undoRaster()
{
    if (undoStackRaster_.isEmpty())
        return;
    QVector<PixelChange> stroke = std::move(undoStackRaster_.last());
    undoStackRaster_.pop_back();

    QVector<PixelChange> redoStroke;
    redoStroke.reserve(stroke.size());
    for (auto &pc : stroke) {
        PixelChange rpc;
        rpc.isMask = pc.isMask;
        rpc.idx = pc.idx;
        rpc.prev = pc.next;
        rpc.next = pc.prev;
        if (pc.isMask) {
            mask_[pc.idx] = static_cast<char>(pc.prev);
        } else {
            pgm_->pixels[static_cast<size_t>(pc.idx)] = pc.prev;
        }
        redoStroke.append(rpc);
    }
    redoStackRaster_.append(redoStroke);

    rebuildRasterCaches();
    rebuildRasterItem();
    emit undoRedoAvailabilityChanged();
    emit operationLogged(tr("撤销栅格编辑"));
}

void TopoEditorView::redoRaster()
{
    if (redoStackRaster_.isEmpty())
        return;
    QVector<PixelChange> stroke = std::move(redoStackRaster_.last());
    redoStackRaster_.pop_back();

    QVector<PixelChange> undoStroke;
    undoStroke.reserve(stroke.size());
    for (auto &pc : stroke) {
        PixelChange upc;
        upc.isMask = pc.isMask;
        upc.idx = pc.idx;
        upc.prev = pc.next;
        upc.next = pc.prev;
        if (pc.isMask) {
            mask_[pc.idx] = static_cast<char>(pc.next);
        } else {
            pgm_->pixels[static_cast<size_t>(pc.idx)] = pc.next;
        }
        undoStroke.append(upc);
    }
    undoStackRaster_.append(undoStroke);

    rebuildRasterCaches();
    rebuildRasterItem();
    emit undoRedoAvailabilityChanged();
    emit operationLogged(tr("重做栅格编辑"));
}

void TopoEditorView::rebuildRasterCaches()
{
    if (!pgm_)
        return;
    mapCache_ = buildMapPixmap();
    maskCache_ = buildMaskPixmap();
}

void TopoEditorView::rebuildRasterItem()
{
    if (rasterPixmapItem_) {
        scene()->removeItem(rasterPixmapItem_);
        delete rasterPixmapItem_;
        rasterPixmapItem_ = nullptr;
    }
    if (maskPixmapItem_) {
        scene()->removeItem(maskPixmapItem_);
        delete maskPixmapItem_;
        maskPixmapItem_ = nullptr;
    }

    if (!pgm_)
        return;

    const double res = yaml_.resolution > 0.0 ? yaml_.resolution : 0.05;
    const double ox = yaml_.origin.size() >= 1 ? yaml_.origin[0] : 0.0;
    const double oy = yaml_.origin.size() >= 2 ? yaml_.origin[1] : 0.0;

    // 地图世界范围：左下 (ox, oy)，右上 (ox + w*res, oy + h*res)
    const double worldW = pgm_->width * res;
    const double worldH = pgm_->height * res;

    if (showRaster_ && !mapCache_.isNull()) {
        rasterPixmapItem_ = new QGraphicsPixmapItem(mapCache_);
        // QPixmap row 0 = PGM row 0 = 地图顶部
        // 地图顶部世界 y = oy + worldH
        const QPointF topLeftScene = worldToScene(QPointF(ox, oy + worldH));
        // 缩放：像素 → 世界米 → 场景
        const double sx = worldW * kScale / mapCache_.width();
        const double sy = worldH * kScale / mapCache_.height();
        rasterPixmapItem_->setPos(topLeftScene);
        rasterPixmapItem_->setTransform(QTransform::fromScale(sx, -sy));
        rasterPixmapItem_->setZValue(-10);
        scene()->addItem(rasterPixmapItem_);
    }

    if (showMask_ && !maskCache_.isNull()) {
        maskPixmapItem_ = new QGraphicsPixmapItem(maskCache_);
        const QPointF topLeftScene = worldToScene(QPointF(ox, oy + worldH));
        const double sx = worldW * kScale / maskCache_.width();
        const double sy = worldH * kScale / maskCache_.height();
        maskPixmapItem_->setPos(topLeftScene);
        maskPixmapItem_->setTransform(QTransform::fromScale(sx, -sy));
        maskPixmapItem_->setZValue(-5);
        scene()->addItem(maskPixmapItem_);
    }
}

QPixmap TopoEditorView::buildMapPixmap() const
{
    if (!pgm_)
        return {};
    const int w = pgm_->width;
    const int h = pgm_->height;

    // 大图采样
    constexpr int kMaxCachePixels = 16 * 1024 * 1024;
    int step = 1;
    while (static_cast<qint64>(w / step) * (h / step) > kMaxCachePixels)
        step <<= 1;

    const int cw = w / step;
    const int ch = h / step;
    const int maxv = pgm_->maxval;

    QImage img(cw, ch, QImage::Format_Grayscale8);
    for (int r = 0; r < ch; ++r) {
        uchar *line = img.scanLine(r);
        for (int c = 0; c < cw; ++c) {
            quint16 val = pgm_->pixels[static_cast<size_t>(r * step * w + c * step)];
            if (maxv > 255)
                val = static_cast<quint16>((static_cast<quint32>(val) * 255) / maxv);
            line[c] = static_cast<uchar>(qMin(255, static_cast<int>(val)));
        }
    }
    return QPixmap::fromImage(img);
}

QPixmap TopoEditorView::buildMaskPixmap() const
{
    if (!pgm_ || mask_.size() != pgm_->pixelCount())
        return {};
    const int w = pgm_->width;
    const int h = pgm_->height;

    int step = 1;
    constexpr int kMaxCachePixels = 16 * 1024 * 1024;
    while (static_cast<qint64>(w / step) * (h / step) > kMaxCachePixels)
        step <<= 1;

    const int cw = w / step;
    const int ch = h / step;
    QImage img(cw, ch, QImage::Format_ARGB32);
    img.fill(Qt::transparent);
    for (int r = 0; r < ch; ++r) {
        for (int c = 0; c < cw; ++c) {
            const int srcIdx = r * step * w + c * step;
            if (static_cast<quint8>(mask_[srcIdx]) <= 20)
                img.setPixelColor(c, r, QColor(255, 0, 0, 120));
        }
    }
    return QPixmap::fromImage(img);
}

void TopoEditorView::beginRasterStroke()
{
    activeStroke_.clear();
    touchedPgm_.clear();
    touchedMask_.clear();
}

void TopoEditorView::finishRasterStroke()
{
    if (activeStroke_.isEmpty())
        return;
    undoStackRaster_.append(std::move(activeStroke_));
    if (undoStackRaster_.size() > kMaxRasterUndo)
        undoStackRaster_.removeFirst();
    redoStackRaster_.clear();
    activeStroke_.clear();
    rebuildRasterCaches();
    rebuildRasterItem();
    emit undoRedoAvailabilityChanged();
    emit operationLogged(tr("栅格编辑已应用"));
}

void TopoEditorView::setPixelWithUndo(int idx, quint16 val, bool isMask)
{
    if (idx < 0)
        return;
    if (isMask) {
        if (idx >= mask_.size())
            return;
        const quint16 prev = static_cast<quint8>(mask_[idx]);
        if (prev == val)
            return;
        if (touchedMask_.contains(idx))
            return;
        touchedMask_.insert(idx);
        mask_[idx] = static_cast<char>(val);
        activeStroke_.append({true, idx, prev, val});
    } else {
        if (!pgm_ || idx >= pgm_->pixelCount())
            return;
        const quint16 prev = pgm_->pixels[static_cast<size_t>(idx)];
        if (prev == val)
            return;
        if (touchedPgm_.contains(idx))
            return;
        touchedPgm_.insert(idx);
        pgm_->pixels[static_cast<size_t>(idx)] = val;
        activeStroke_.append({false, idx, prev, val});
    }
}

void TopoEditorView::applyRasterBrushAtCanvas(const QPointF &canvasPt)
{
    if (!pgm_)
        return;
    const QPointF w = sceneToWorld(canvasPt);
    const int centerIdx = worldToPixelIdx(w);
    if (centerIdx < 0)
        return;
    const QVector<int> idxs = pixelsInRadius(centerIdx);
    const bool isMask = (tool_ == Tool::RasterMask);
    rasterFillPixels(idxs, isMask);
}

void TopoEditorView::commitRasterLine(const QPointF &a, const QPointF &b)
{
    const int idxA = worldToPixelIdx(a);
    const int idxB = worldToPixelIdx(b);
    if (idxA < 0 || idxB < 0)
        return;
    QVector<int> lineIdxs;
    thickLinePixelIdxs(idxA, idxB, lineIdxs);
    const bool isMask = (tool_ == Tool::RasterMask);
    rasterFillPixels(lineIdxs, isMask);
}

void TopoEditorView::commitRasterRect(const QPointF &a, const QPointF &b)
{
    const int idxA = worldToPixelIdx(a);
    const int idxB = worldToPixelIdx(b);
    if (idxA < 0 || idxB < 0 || !pgm_)
        return;
    const int w = pgm_->width;
    const int h = pgm_->height;
    const int r1 = idxA / w;
    const int c1 = idxA % w;
    const int r2 = idxB / w;
    const int c2 = idxB % w;
    const int rmin = std::max(0, std::min(r1, r2));
    const int rmax = std::min(h - 1, std::max(r1, r2));
    const int cmin = std::max(0, std::min(c1, c2));
    const int cmax = std::min(w - 1, std::max(c1, c2));
    const bool isMask = (tool_ == Tool::RasterMask);

    // 矩形轮廓
    QVector<int> outline;
    for (int c = cmin; c <= cmax; ++c) {
        outline.append(rmin * w + c);
        if (rmax != rmin) outline.append(rmax * w + c);
    }
    for (int r = rmin + 1; r < rmax; ++r) {
        outline.append(r * w + cmin);
        if (cmax != cmin) outline.append(r * w + cmax);
    }
    QVector<int> thickOutline;
    for (int idx : outline) {
        const QVector<int> ring = pixelsInRadius(idx);
        for (int p : ring) {
            if (!thickOutline.contains(p))
                thickOutline.append(p);
        }
    }
    rasterFillPixels(thickOutline, isMask);

    // 填充矩形内部（橡皮时强制填充，其他工具看复选框）
    const bool shouldFill = (tool_ == Tool::RasterErase) || (rasterFill_ && !isMask);
    if (shouldFill) {
        quint16 fillVal;
        if (tool_ == Tool::RasterErase)
            fillVal = static_cast<quint16>(pgm_->maxval);
        else
            fillVal = 0;
        for (int r = rmin + 1; r < rmax; ++r) {
            for (int c = cmin + 1; c < cmax; ++c) {
                setPixelWithUndo(r * w + c, fillVal, false);
            }
        }
    }
}

void TopoEditorView::rasterFillPixels(const QVector<int> &idxs, bool isMask)
{
    if (!pgm_)
        return;
    quint16 pixelVal;
    if (isMask) {
        pixelVal = 0;
    } else if (tool_ == Tool::RasterPaint) {
        pixelVal = 0;
    } else if (tool_ == Tool::RasterErase) {
        pixelVal = static_cast<quint16>(pgm_->maxval);
    } else { // Unscan
        pixelVal = static_cast<quint16>(qRound(pgm_->maxval * 0.8039));
    }
    for (int idx : idxs)
        setPixelWithUndo(idx, pixelVal, isMask);
}

QVector<int> TopoEditorView::pixelsInRadius(int centerIdx) const
{
    QVector<int> out;
    if (!pgm_ || centerIdx < 0)
        return out;
    const int w = pgm_->width;
    const int h = pgm_->height;
    const int cr = centerIdx / w;
    const int cc = centerIdx % w;
    const int rad = brushRadius_;
    for (int dr = -rad; dr <= rad; ++dr) {
        const int r = cr + dr;
        if (r < 0 || r >= h) continue;
        for (int dc = -rad; dc <= rad; ++dc) {
            const int c = cc + dc;
            if (c < 0 || c >= w) continue;
            if (dr * dr + dc * dc <= rad * rad)
                out.append(r * w + c);
        }
    }
    return out;
}

void TopoEditorView::thickLinePixelIdxs(int idxA, int idxB, QVector<int> &out) const
{
    if (!pgm_ || idxA < 0 || idxB < 0)
        return;
    // Bresenham 直线连接，每步加笔刷圆
    const int w = pgm_->width;
    const int h = pgm_->height;
    const int x0 = idxA % w;
    const int y0 = idxA / w;
    const int x1 = idxB % w;
    const int y1 = idxB / w;
    const int dx = std::abs(x1 - x0);
    const int dy = std::abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1;
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;
    int x = x0, y = y0;
    QSet<int> seen;
    while (true) {
        if (x >= 0 && x < w && y >= 0 && y < h) {
            const int baseIdx = y * w + x;
            if (!seen.contains(baseIdx)) {
                seen.insert(baseIdx);
                const QVector<int> ring = pixelsInRadius(baseIdx);
                for (int p : ring) {
                    if (!seen.contains(p)) {
                        seen.insert(p);
                        out.append(p);
                    }
                }
            }
        }
        if (x == x1 && y == y1) break;
        const int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x += sx; }
        if (e2 < dx)  { err += dx; y += sy; }
    }
}

void TopoEditorView::updateRasterCursorCircle(const QPointF &worldPos)
{
    if (!pgm_)
        return;
    const QPointF sc = worldToScene(worldPos);
    const double nr = brushRadius_ * (yaml_.resolution > 0.0 ? yaml_.resolution : 0.05) * kScale;
    if (!rasterCursorCircle_) {
        rasterCursorCircle_ = new QGraphicsEllipseItem;
        rasterCursorCircle_->setPen(QPen(QColor(255, 120, 0, 200), 1.5));
        rasterCursorCircle_->setBrush(QColor(255, 120, 0, 40));
        rasterCursorCircle_->setZValue(40);
        scene()->addItem(rasterCursorCircle_);
    }
    rasterCursorCircle_->setRect(sc.x() - nr, sc.y() - nr, 2.0 * nr, 2.0 * nr);
    rasterCursorCircle_->show();
}

void TopoEditorView::clearRasterCursorCircle()
{
    if (rasterCursorCircle_) {
        if (rasterCursorCircle_->scene())
            scene()->removeItem(rasterCursorCircle_);
        delete rasterCursorCircle_;
        rasterCursorCircle_ = nullptr;
    }
}

void TopoEditorView::commitRasterPolyline()
{
    if (rasterPolyDraft_.size() < 2)
        return;
    const bool isMask = (tool_ == Tool::RasterMask);
    beginRasterStroke();
    QVector<int> allIdxs;
    for (int i = 1; i < rasterPolyDraft_.size(); ++i) {
        const int ia = worldToPixelIdx(rasterPolyDraft_[i - 1]);
        const int ib = worldToPixelIdx(rasterPolyDraft_[i]);
        if (ia >= 0 && ib >= 0)
            thickLinePixelIdxs(ia, ib, allIdxs);
    }
    rasterFillPixels(allIdxs, isMask);
    finishRasterStroke();
    rasterPolyDraft_.clear();
    rebuildRasterCaches();
    rebuildRasterItem();
    emit operationLogged(tr("栅格折线已提交"));
}

void TopoEditorView::commitRasterPolygon()
{
    if (rasterPolyDraft_.size() < 3)
        return;
    const bool isMask = (tool_ == Tool::RasterMask);
    beginRasterStroke();

    // 绘制所有边
    QVector<int> outlineIdxs;
    for (int i = 1; i < rasterPolyDraft_.size(); ++i) {
        const int ia = worldToPixelIdx(rasterPolyDraft_[i - 1]);
        const int ib = worldToPixelIdx(rasterPolyDraft_[i]);
        if (ia >= 0 && ib >= 0)
            thickLinePixelIdxs(ia, ib, outlineIdxs);
    }
    // 闭合边
    {
        const int ia = worldToPixelIdx(rasterPolyDraft_.last());
        const int ib = worldToPixelIdx(rasterPolyDraft_.first());
        if (ia >= 0 && ib >= 0)
            thickLinePixelIdxs(ia, ib, outlineIdxs);
    }
    rasterFillPixels(outlineIdxs, isMask);

    // 填充内部（橡皮时强制填充；障碍/未知/禁区看复选框）
    const bool shouldFill = (tool_ == Tool::RasterErase) || rasterFill_;
    if (shouldFill) {
        rasterFillPolygonInterior(outlineIdxs);
    }

    finishRasterStroke();
    rasterPolyDraft_.clear();
    rebuildRasterCaches();
    rebuildRasterItem();
    emit operationLogged(tr("栅格多边形已提交"));
}

void TopoEditorView::rasterFillPolygonInterior(const QVector<int> &outlineIdxs)
{
    if (!pgm_ || outlineIdxs.isEmpty())
        return;

    const int w = pgm_->width;
    const int h = pgm_->height;
    const bool isMask = (tool_ == Tool::RasterMask);

    // 取多边形顶点的像素索引，计算内部一个种子点（顶点平均位置）
    QVector<int> vertexIdxs;
    for (const QPointF &vp : rasterPolyDraft_) {
        const int vi = worldToPixelIdx(vp);
        if (vi >= 0)
            vertexIdxs.append(vi);
    }
    if (vertexIdxs.isEmpty())
        return;

    // 多边形几何中心作为种子候选
    double sumR = 0, sumC = 0;
    for (int vi : vertexIdxs) {
        sumR += vi / w;
        sumC += vi % w;
    }
    int seedR = static_cast<int>(sumR / vertexIdxs.size());
    int seedC = static_cast<int>(sumC / vertexIdxs.size());
    int seedIdx = seedR * w + seedC;

    // 轮廓集合
    QSet<int> outlineSet;
    outlineSet.reserve(outlineIdxs.size());
    for (int idx : outlineIdxs)
        outlineSet.insert(idx);

    // 如果种子落在轮廓上，沿行方向找最近的内部点
    if (outlineSet.contains(seedIdx)) {
        bool found = false;
        for (int spread = 1; spread < std::max(w, h); ++spread) {
            for (int dr = -spread; dr <= spread && !found; ++dr) {
                for (int dc = -spread; dc <= spread && !found; ++dc) {
                    if (std::abs(dr) != spread && std::abs(dc) != spread)
                        continue;
                    const int nr = seedR + dr;
                    const int nc = seedC + dc;
                    if (nr < 0 || nr >= h || nc < 0 || nc >= w)
                        continue;
                    const int nidx = nr * w + nc;
                    if (!outlineSet.contains(nidx)) {
                        seedIdx = nidx;
                        found = true;
                    }
                }
            }
        }
        if (!found)
            return; // 无法找到内部种子点
        if (outlineSet.contains(seedIdx))
            return;
    }

    // BFS 洪水填充
    quint16 pixelVal;
    if (isMask) {
        pixelVal = 0;
    } else if (tool_ == Tool::RasterErase) {
        pixelVal = static_cast<quint16>(pgm_->maxval);
    } else if (tool_ == Tool::RasterUnscan) {
        pixelVal = static_cast<quint16>(qRound(pgm_->maxval * 0.8039));
    } else { // Paint
        pixelVal = 0;
    }

    QSet<int> visited = outlineSet; // 轮廓不可穿越
    QQueue<int> q;
    q.enqueue(seedIdx);
    visited.insert(seedIdx);

    while (!q.empty()) {
        const int cur = q.dequeue();
        setPixelWithUndo(cur, pixelVal, isMask);

        const int r = cur / w;
        const int c = cur % w;
        const int neighbors[] = {
            (r > 0)     ? cur - w : -1,
            (r < h - 1) ? cur + w : -1,
            (c > 0)     ? cur - 1 : -1,
            (c < w - 1) ? cur + 1 : -1,
        };
        for (int nb : neighbors) {
            if (nb >= 0 && !visited.contains(nb)) {
                visited.insert(nb);
                q.enqueue(nb);
            }
        }
    }
}
