/**
******************************************************************************
*
* @file       MapEditorView.cpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      栅格地图画布：显示、绘制和测距。
*
*****************************************************************************/

#include "MapEditorView.hpp"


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

#include <QtGlobal>

#include <algorithm>
#include <cmath>


MapEditorView::MapEditorView(QWidget *parent)
    : QGraphicsView(parent)
    , measureClearTimer_(this)
{
    setScene(new QGraphicsScene(this));
    setRenderHint(QPainter::Antialiasing, true);
    setDragMode(QGraphicsView::ScrollHandDrag);
    setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    setMouseTracking(true);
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

void MapEditorView::zoomIn()
{
    constexpr double kFactor = 1.15;
    scale(kFactor, kFactor);
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

void MapEditorView::zoomOut()
{
    constexpr double kFactor = 1.15;
    scale(1.0 / kFactor, 1.0 / kFactor);
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

void MapEditorView::zoomReset()
{
    resetTransform();
    scale(1.0, -1.0);
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

void MapEditorView::setTool(Tool t)
{
    clearMeasureOverlay();
    initialPoseDragging_ = false;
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
    const bool isRaster = (t == Tool::RasterPaint || t == Tool::RasterErase ||
                           t == Tool::RasterUnscan || t == Tool::RasterMask);
    setDragMode((t == Tool::Select && !isRaster) ? QGraphicsView::ScrollHandDrag : QGraphicsView::NoDrag);
}

QPointF MapEditorView::sceneToWorld(const QPointF &scenePt) const
{
    return QPointF(scenePt.x() / kScale, scenePt.y() / kScale);
}

QPointF MapEditorView::worldToScene(const QPointF &w) const
{
    return QPointF(w.x() * kScale, w.y() * kScale);
}

void MapEditorView::newProject()
{
    pgm_.reset();
    yaml_ = RosMapYaml{};
    mask_.clear();
    undoStackRaster_.clear();
    redoStackRaster_.clear();
    activeStroke_.clear();
    touchedPgm_.clear();
    touchedMask_.clear();
    rebuildScene();
}

void MapEditorView::rebuildScene()
{
    scene()->clear();
    rasterDraftItem_ = nullptr;
    rasterCursorCircle_ = nullptr;
    rasterPixmapItem_ = nullptr;
    maskPixmapItem_ = nullptr;
    liveMapItem_ = nullptr;
    liveRobotItem_ = nullptr;
    liveRobotHeading_ = nullptr;
    liveOriginX_ = nullptr;
    liveOriginY_ = nullptr;
    rasterPreviewItem_ = nullptr;
    measureClearTimer_.stop();
    measureDragging_ = false;
    measureLine_ = nullptr;
    measureText_ = nullptr;
    initialPoseArrow_ = nullptr;
    initialPoseDragging_ = false;
    hasInitialPoseMarker_ = false;
    emit initialPoseCleared();

    // 固定场景范围，避免 clear() 后瞬间「无图元」导致 sceneRect/滚动条重算，视口抖一下
    const double halfScene = 2500.0 * kScale; // ±2500 m（场景坐标）
    scene()->setSceneRect(-halfScene, -halfScene, 2.0 * halfScene, 2.0 * halfScene);

    rebuildRasterItem();

    rebuildLiveOverlay();
}

void MapEditorView::setLiveOccupancyMap(const QImage &image, double resolution, double originX, double originY)
{
    liveMapImage_ = image;
    liveMapResolution_ = resolution;
    liveMapOriginX_ = originX;
    liveMapOriginY_ = originY;
    rebuildLiveOverlay();
}

void MapEditorView::setLiveRobotPose(double x, double y, double yaw)
{
    liveRobotPoseValid_ = true;
    liveRobotX_ = x;
    liveRobotY_ = y;
    liveRobotYaw_ = yaw;
    rebuildLiveRobotOverlay();
}

void MapEditorView::setInitialPoseMarker(double x, double y, double yawRadians)
{
    hasInitialPoseMarker_ = true;
    initialMarkerX_ = x;
    initialMarkerY_ = y;
    initialMarkerYaw_ = yawRadians;
    const QPointF anchor = worldToScene(QPointF(x, y));
    constexpr double length = 0.8 * kScale;
    updateInitialPoseVisual(anchor, anchor + QPointF(length * std::cos(yawRadians),
                                                     length * std::sin(yawRadians)));
}

void MapEditorView::updateInitialPoseVisual(const QPointF &sceneA, const QPointF &sceneB)
{
    if (!initialPoseArrow_) {
        initialPoseArrow_ = new QGraphicsPathItem;
        QPen pen(QColor(20, 110, 230), 3);
        pen.setCosmetic(true);
        initialPoseArrow_->setPen(pen);
        initialPoseArrow_->setZValue(35);
        initialPoseArrow_->setAcceptedMouseButtons(Qt::NoButton);
        scene()->addItem(initialPoseArrow_);
    }
    QPainterPath path;
    const double radius = 0.15 * kScale;
    path.addEllipse(sceneA, radius, radius);
    const QPointF delta = sceneB - sceneA;
    const double distance = std::hypot(delta.x(), delta.y());
    if (distance > 1.0) {
        const QPointF forward = delta / distance;
        const QPointF side(-forward.y(), forward.x());
        path.moveTo(sceneA);
        path.lineTo(sceneB);
        path.moveTo(sceneB - forward * 0.25 * kScale + side * 0.14 * kScale);
        path.lineTo(sceneB);
        path.lineTo(sceneB - forward * 0.25 * kScale - side * 0.14 * kScale);
    }
    initialPoseArrow_->setPath(path);
}

void MapEditorView::rebuildLiveOverlay()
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

void MapEditorView::rebuildLiveRobotOverlay()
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

void MapEditorView::updateCursorHud(const QPoint &viewportPos)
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

void MapEditorView::clearSpacePanState()
{
    if (viewport()->mouseGrabber() == viewport())
        viewport()->releaseMouse();
    spaceDown_ = false;
    spacePanDragging_ = false;
    viewport()->unsetCursor();
}

void MapEditorView::updateSpacePanCursor()
{
    if (!spaceDown_) {
        viewport()->unsetCursor();
        return;
    }
    viewport()->setCursor(spacePanDragging_ ? Qt::ClosedHandCursor : Qt::OpenHandCursor);
}

void MapEditorView::keyPressEvent(QKeyEvent *event)
{
    if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
        spaceDown_ = true;
        updateSpacePanCursor();
        event->accept();
        return;
    }
    QGraphicsView::keyPressEvent(event);
}

void MapEditorView::keyReleaseEvent(QKeyEvent *event)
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

void MapEditorView::focusOutEvent(QFocusEvent *event)
{
    clearSpacePanState();
    QGraphicsView::focusOutEvent(event);
}

void MapEditorView::enterEvent(QEvent *event)
{
    QGraphicsView::enterEvent(event);
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
    if (spaceDown_)
        updateSpacePanCursor();
}

void MapEditorView::leaveEvent(QEvent *event)
{
    if (cursorHud_)
        cursorHud_->hide();
    clearRasterCursorCircle();
    QGraphicsView::leaveEvent(event);
}

void MapEditorView::clearMeasureOverlay()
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

void MapEditorView::updateMeasureVisual(const QPointF &sceneA, const QPointF &sceneB)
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

void MapEditorView::mousePressEvent(QMouseEvent *event)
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

    if (tool_ == Tool::InitialPose && event->button() == Qt::LeftButton) {
        if (!pgm_ && liveMapImage_.isNull()) {
            emit operationLogged(tr("请先导入地图或等待实时栅格地图"));
            event->accept();
            return;
        }
        initialPoseAnchorScene_ = sp;
        initialPoseDragging_ = true;
        updateInitialPoseVisual(sp, sp);
        event->accept();
        return;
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

    QGraphicsView::mousePressEvent(event);
}

void MapEditorView::mouseMoveEvent(QMouseEvent *event)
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

    if (tool_ == Tool::InitialPose && initialPoseDragging_) {
        updateInitialPoseVisual(initialPoseAnchorScene_, mapToScene(event->pos()));
        event->accept();
        return;
    }

    if (tool_ == Tool::Measure && measureDragging_) {
        updateMeasureVisual(measureAnchorScene_, mapToScene(event->pos()));
        event->accept();
        return;
    }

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

    QGraphicsView::mouseMoveEvent(event);
}

void MapEditorView::mouseReleaseEvent(QMouseEvent *event)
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
    if (tool_ == Tool::InitialPose && event->button() == Qt::LeftButton && initialPoseDragging_) {
        initialPoseDragging_ = false;
        const QPointF end = mapToScene(event->pos());
        const QPointF delta = sceneToWorld(end - initialPoseAnchorScene_);
        if (std::hypot(delta.x(), delta.y()) < 0.2) {
            if (hasInitialPoseMarker_)
                setInitialPoseMarker(initialMarkerX_, initialMarkerY_, initialMarkerYaw_);
            else if (initialPoseArrow_) {
                scene()->removeItem(initialPoseArrow_);
                delete initialPoseArrow_;
                initialPoseArrow_ = nullptr;
            }
            emit operationLogged(tr("请从初始位置按住并拖动，画出朝向箭头"));
            event->accept();
            return;
        }
        const QPointF world = sceneToWorld(initialPoseAnchorScene_);
        emit initialPoseSelected(world.x(), world.y(), std::atan2(delta.y(), delta.x()));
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

void MapEditorView::wheelEvent(QWheelEvent *event)
{
    constexpr double kFactor = 1.15;
    if (event->angleDelta().y() > 0)
        scale(kFactor, kFactor);
    else
        scale(1.0 / kFactor, 1.0 / kFactor);
    event->accept();
    updateCursorHud(viewport()->mapFromGlobal(QCursor::pos()));
}

bool MapEditorView::hasRasterMap() const
{
    return pgm_ && pgm_->width > 0 && pgm_->height > 0;
}

bool MapEditorView::loadRasterMap(const QString &yamlPath, QString *err)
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

bool MapEditorView::saveRasterMap(const QString &yamlAbsDir, const QString &pgmFilename, QString *err)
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

bool MapEditorView::saveMaskMap(const QString &yamlAbsDir, const QString &pgmFilename, QString *err)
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

void MapEditorView::setShowRaster(bool on)
{
    showRaster_ = on;
    rebuildRasterItem();
}

void MapEditorView::setShowMask(bool on)
{
    showMask_ = on;
    rebuildRasterItem();
}

void MapEditorView::setBrushRadius(int r)
{
    brushRadius_ = std::max(1, std::min(r, 60));
}

bool MapEditorView::canUndoRaster() const
{
    return !undoStackRaster_.isEmpty();
}

bool MapEditorView::canRedoRaster() const
{
    return !redoStackRaster_.isEmpty();
}

int MapEditorView::worldToPixelIdx(const QPointF &worldPt) const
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

QPointF MapEditorView::pixelIdxToWorld(int idx) const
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

void MapEditorView::translateMapData(double dx, double dy)
{
    // 栅格地图：平移 YAML origin
    if (pgm_) {
        if (yaml_.origin.size() >= 2) {
            yaml_.origin[0] += dx;
            yaml_.origin[1] += dy;
        }
        // YAML rawText 粗略更新
        yaml_.rawText = serializeRosMapYaml(yaml_, yaml_.image);
    }

    rebuildScene();
    emit operationLogged(tr("平移地图：Δx=%1 m, Δy=%2 m").arg(dx, 0, 'f', 3).arg(dy, 0, 'f', 3));
}

void MapEditorView::rotateMapData(double cx, double cy, double angleDeg)
{
    const double kPi = 3.14159265358979323846;
    const double rad = angleDeg * kPi / 180.0;
    const double c = std::cos(rad);
    const double s = std::sin(rad);

    // 栅格地图旋转
    if (pgm_ && yaml_.resolution > 0.0) {
        rotatePgmAndMask(cx, cy, c, s);
    }

    rebuildScene();
    emit operationLogged(tr("旋转地图：角度=%1°，中心 (%2, %3)").arg(angleDeg, 0, 'f', 2).arg(cx, 0, 'f', 2).arg(cy, 0, 'f', 2));
}

void MapEditorView::rotatePgmAndMask(double cx, double cy, double cosA, double sinA)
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

void MapEditorView::undoRaster()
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

void MapEditorView::redoRaster()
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

void MapEditorView::rebuildRasterCaches()
{
    if (!pgm_)
        return;
    mapCache_ = buildMapPixmap();
    maskCache_ = buildMaskPixmap();
}

void MapEditorView::rebuildRasterItem()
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

QPixmap MapEditorView::buildMapPixmap() const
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

QPixmap MapEditorView::buildMaskPixmap() const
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

void MapEditorView::beginRasterStroke()
{
    activeStroke_.clear();
    touchedPgm_.clear();
    touchedMask_.clear();
}

void MapEditorView::finishRasterStroke()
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

void MapEditorView::setPixelWithUndo(int idx, quint16 val, bool isMask)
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

void MapEditorView::applyRasterBrushAtCanvas(const QPointF &canvasPt)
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

void MapEditorView::commitRasterLine(const QPointF &a, const QPointF &b)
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

void MapEditorView::commitRasterRect(const QPointF &a, const QPointF &b)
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

void MapEditorView::rasterFillPixels(const QVector<int> &idxs, bool isMask)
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

QVector<int> MapEditorView::pixelsInRadius(int centerIdx) const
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

void MapEditorView::thickLinePixelIdxs(int idxA, int idxB, QVector<int> &out) const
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

void MapEditorView::updateRasterCursorCircle(const QPointF &worldPos)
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

void MapEditorView::clearRasterCursorCircle()
{
    if (rasterCursorCircle_) {
        if (rasterCursorCircle_->scene())
            scene()->removeItem(rasterCursorCircle_);
        delete rasterCursorCircle_;
        rasterCursorCircle_ = nullptr;
    }
}

void MapEditorView::commitRasterPolyline()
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

void MapEditorView::commitRasterPolygon()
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

void MapEditorView::rasterFillPolygonInterior(const QVector<int> &outlineIdxs)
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
