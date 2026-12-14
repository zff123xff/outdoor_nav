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
#include <QRegularExpression>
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
#include <QtEndian>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <vector>

namespace {

struct PcdField {
    QString name;
    int size = 0;
    char type = 'F';
    int count = 1;
    int offset = 0;
};

struct PcdHeader {
    QVector<PcdField> fields;
    qint64 points = 0;
    qint64 dataOffset = 0;
    int pointStep = 0;
    QString dataType;
};

bool parsePcdHeader(QFile &file, PcdHeader &header, QString *error)
{
    QStringList names;
    QVector<int> sizes;
    QVector<QChar> types;
    QVector<int> counts;
    qint64 points = 0;
    while (!file.atEnd()) {
        const QString line = QString::fromLatin1(file.readLine()).trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('#')))
            continue;
        const QStringList parts = line.split(QRegularExpression(QStringLiteral("\\s+")), Qt::SkipEmptyParts);
        if (parts.isEmpty())
            continue;
        const QString key = parts[0].toUpper();
        if (key == QLatin1String("FIELDS") || key == QLatin1String("FIELD")) {
            names = parts.mid(1);
        } else if (key == QLatin1String("SIZE")) {
            for (int i = 1; i < parts.size(); ++i) sizes.append(parts[i].toInt());
        } else if (key == QLatin1String("TYPE")) {
            for (int i = 1; i < parts.size(); ++i) types.append(parts[i].isEmpty() ? QChar('F') : parts[i][0]);
        } else if (key == QLatin1String("COUNT")) {
            for (int i = 1; i < parts.size(); ++i) counts.append(parts[i].toInt());
        } else if (key == QLatin1String("POINTS") && parts.size() > 1) {
            points = parts[1].toLongLong();
        } else if (key == QLatin1String("WIDTH") && points == 0 && parts.size() > 1) {
            points = parts[1].toLongLong();
        } else if (key == QLatin1String("DATA") && parts.size() > 1) {
            header.dataType = parts[1].toLower();
            header.dataOffset = file.pos();
            break;
        }
    }

    if (header.dataType.isEmpty() || names.isEmpty() || points <= 0) {
        if (error) *error = QObject::tr("PCD 文件头缺少 FIELDS、POINTS 或 DATA");
        return false;
    }
    if (sizes.size() != names.size() || types.size() != names.size()) {
        if (error) *error = QObject::tr("PCD 字段 SIZE/TYPE 与 FIELDS 数量不一致");
        return false;
    }
    if (counts.isEmpty()) counts.fill(1, names.size());
    if (counts.size() != names.size()) {
        if (error) *error = QObject::tr("PCD 字段 COUNT 与 FIELDS 数量不一致");
        return false;
    }

    header.points = points;
    int offset = 0;
    for (int i = 0; i < names.size(); ++i) {
        if (sizes[i] <= 0 || counts[i] <= 0 || (types[i] != QLatin1Char('F') &&
            types[i] != QLatin1Char('I') && types[i] != QLatin1Char('U'))) {
            if (error) *error = QObject::tr("PCD 字段类型无效：%1").arg(names[i]);
            return false;
        }
        PcdField field;
        field.name = names[i].toLower();
        field.size = sizes[i];
        field.type = types[i].toLatin1();
        field.count = counts[i];
        field.offset = offset;
        header.fields.append(field);
        offset += field.size * field.count;
    }
    header.pointStep = offset;
    if (header.points > 100000000) {
        if (error) *error = QObject::tr("PCD 点数过大，拒绝加载");
        return false;
    }
    return true;
}

double pcdScalar(const uchar *p, int size, char type)
{
    if (type == 'F' && size == 4) {
        quint32 bits;
        std::memcpy(&bits, p, sizeof(bits));
        bits = qFromLittleEndian(bits);
        float value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    if (type == 'F' && size == 8) {
        quint64 bits;
        std::memcpy(&bits, p, sizeof(bits));
        bits = qFromLittleEndian(bits);
        double value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    if (type == 'I') {
        if (size == 1) return static_cast<qint8>(*p);
        if (size == 2) return qFromLittleEndian<qint16>(p);
        if (size == 4) return qFromLittleEndian<qint32>(p);
        if (size == 8) return static_cast<double>(qFromLittleEndian<qint64>(p));
    }
    if (type == 'U') {
        if (size == 1) return *p;
        if (size == 2) return qFromLittleEndian<quint16>(p);
        if (size == 4) return qFromLittleEndian<quint32>(p);
        if (size == 8) return static_cast<double>(qFromLittleEndian<quint64>(p));
    }
    return std::numeric_limits<double>::quiet_NaN();
}

bool decompressLzf(const uchar *input, size_t inputSize, uchar *output, size_t outputSize)
{
    const uchar *in = input;
    const uchar *inEnd = input + inputSize;
    uchar *out = output;
    uchar *outEnd = output + outputSize;
    while (in < inEnd) {
        const unsigned int control = *in++;
        if (control < 32) {
            const size_t length = control + 1;
            if (static_cast<size_t>(inEnd - in) < length || static_cast<size_t>(outEnd - out) < length)
                return false;
            std::memcpy(out, in, length);
            in += length;
            out += length;
        } else {
            size_t length = control >> 5;
            size_t offset = (control & 0x1f) << 8;
            if (length == 7) {
                if (in >= inEnd) return false;
                length += *in++;
            }
            if (in >= inEnd) return false;
            offset += *in++;
            length += 2;
            if (offset + 1 > static_cast<size_t>(out - output) ||
                static_cast<size_t>(outEnd - out) < length)
                return false;
            uchar *reference = out - offset - 1;
            while (length--) *out++ = *reference++;
        }
    }
    return out == outEnd;
}

QTransform mapImageTransform(double originX, double originY, double yaw,
                             double worldWidth, double worldHeight,
                             int imageWidth, int imageHeight, double scale)
{
    const double sx = worldWidth * scale / imageWidth;
    const double sy = worldHeight * scale / imageHeight;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    return QTransform(sx * c, sx * s, sy * s, -sy * c,
                      scale * (originX - s * worldHeight),
                      scale * (originY + c * worldHeight));
}

} // namespace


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
    liveMapAutoFitDone_ = false;
    fitLiveMap();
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
    if (navigationGoalDragging_) {
        navigationGoalDragging_ = false;
        if (navigationGoalArrow_) {
            scene()->removeItem(navigationGoalArrow_);
            delete navigationGoalArrow_;
            navigationGoalArrow_ = nullptr;
        }
    }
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
    pcdImage_ = QImage();
    hasNavigationGoalMarker_ = false;
    yaml_ = RosMapYaml{};
    mask_.clear();
    undoStackRaster_.clear();
    redoStackRaster_.clear();
    activeStroke_.clear();
    touchedPgm_.clear();
    touchedMask_.clear();
    rebuildScene();
}

bool MapEditorView::loadPcdMap(const QString &pcdPath, QString *error)
{
    QFile file(pcdPath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (error) *error = file.errorString();
        return false;
    }
    PcdHeader header;
    if (!parsePcdHeader(file, header, error))
        return false;

    int xField = -1;
    int yField = -1;
    int xAscii = -1;
    int yAscii = -1;
    for (int i = 0; i < header.fields.size(); ++i) {
        if (header.fields[i].name == QLatin1String("x")) { xField = i; xAscii = i; }
        if (header.fields[i].name == QLatin1String("y")) { yField = i; yAscii = i; }
    }
    if (xField < 0 || yField < 0 || header.fields[xField].count < 1 || header.fields[yField].count < 1) {
        if (error) *error = tr("PCD 必须包含标量 x 和 y 字段");
        return false;
    }

    QByteArray compressedPayload;
    QByteArray uncompressed;
    QVector<qint64> soaOffsets(header.fields.size(), 0);
    const uchar *binaryData = nullptr;
    uchar *mappedData = nullptr;
    qint64 expectedBinaryBytes = header.points * static_cast<qint64>(header.pointStep);
    if (expectedBinaryBytes <= 0 || expectedBinaryBytes > 512LL * 1024 * 1024) {
        if (error) *error = tr("PCD 二进制数据超过 512 MiB 安全上限");
        return false;
    }
    if (header.dataType == QLatin1String("binary")) {
        if (file.size() - header.dataOffset < expectedBinaryBytes) {
            if (error) *error = tr("PCD 二进制点数据不完整");
            return false;
        }
        mappedData = file.map(header.dataOffset, expectedBinaryBytes);
        if (!mappedData) {
            if (error) *error = tr("无法映射 PCD 二进制点数据");
            return false;
        }
        binaryData = mappedData;
    } else if (header.dataType == QLatin1String("binary_compressed")) {
        QByteArray sizes = file.read(8);
        if (sizes.size() != 8) {
            if (error) *error = tr("PCD 压缩数据长度头不完整");
            return false;
        }
        const quint32 compressedSize = qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(sizes.constData()));
        const quint32 uncompressedSize = qFromLittleEndian<quint32>(reinterpret_cast<const uchar *>(sizes.constData() + 4));
        if (uncompressedSize != static_cast<quint64>(expectedBinaryBytes) ||
            compressedSize > static_cast<quint32>(file.size() - file.pos())) {
            if (error) *error = tr("PCD 压缩数据尺寸与点数不匹配");
            return false;
        }
        compressedPayload = file.read(compressedSize);
        uncompressed.resize(static_cast<int>(uncompressedSize));
        if (compressedPayload.size() != static_cast<int>(compressedSize) ||
            !decompressLzf(reinterpret_cast<const uchar *>(compressedPayload.constData()),
                           static_cast<size_t>(compressedPayload.size()),
                           reinterpret_cast<uchar *>(uncompressed.data()),
                           static_cast<size_t>(uncompressed.size()))) {
            if (error) *error = tr("PCD LZF 压缩数据解码失败");
            return false;
        }
        qint64 offset = 0;
        for (int i = 0; i < header.fields.size(); ++i) {
            soaOffsets[i] = offset;
            offset += static_cast<qint64>(header.fields[i].size) * header.fields[i].count * header.points;
        }
        binaryData = reinterpret_cast<const uchar *>(uncompressed.constData());
    } else if (header.dataType != QLatin1String("ascii")) {
        if (error) *error = tr("不支持的 PCD DATA 格式：%1").arg(header.dataType);
        return false;
    }

    auto scanCoordinates = [&](const std::function<bool(double, double)> &visitor) -> bool {
        if (header.dataType == QLatin1String("ascii")) {
            if (!file.seek(header.dataOffset)) return false;
            qint64 readPoints = 0;
            while (!file.atEnd() && readPoints < header.points) {
                const QByteArray line = file.readLine();
                const QStringList values = QString::fromLatin1(line).trimmed().split(
                    QRegularExpression(QStringLiteral("\\s+")), Qt::SkipEmptyParts);
                if (values.isEmpty()) continue;
                if (values.size() <= std::max(xAscii, yAscii)) return false;
                bool xOk = false, yOk = false;
                const double x = values[xAscii].toDouble(&xOk);
                const double y = values[yAscii].toDouble(&yOk);
                if (!xOk || !yOk || !std::isfinite(x) || !std::isfinite(y)) return false;
                if (!visitor(x, y)) return false;
                ++readPoints;
            }
            return readPoints == header.points;
        }
        for (qint64 i = 0; i < header.points; ++i) {
            const uchar *xPtr;
            const uchar *yPtr;
            if (header.dataType == QLatin1String("binary")) {
                const uchar *point = binaryData + i * header.pointStep;
                xPtr = point + header.fields[xField].offset;
                yPtr = point + header.fields[yField].offset;
            } else {
                xPtr = binaryData + soaOffsets[xField] + i * header.fields[xField].size * header.fields[xField].count;
                yPtr = binaryData + soaOffsets[yField] + i * header.fields[yField].size * header.fields[yField].count;
            }
            const double x = pcdScalar(xPtr, header.fields[xField].size, header.fields[xField].type);
            const double y = pcdScalar(yPtr, header.fields[yField].size, header.fields[yField].type);
            if (!std::isfinite(x) || !std::isfinite(y) || !visitor(x, y)) return false;
        }
        return true;
    };

    double minX = std::numeric_limits<double>::infinity();
    double maxX = -std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity();
    double maxY = -std::numeric_limits<double>::infinity();
    if (!scanCoordinates([&](double x, double y) {
            minX = std::min(minX, x); maxX = std::max(maxX, x);
            minY = std::min(minY, y); maxY = std::max(maxY, y);
            return true;
        }) || !std::isfinite(minX) || !std::isfinite(maxY)) {
        if (mappedData) file.unmap(mappedData);
        if (error) *error = tr("PCD 坐标数据无效或点数与文件内容不一致");
        return false;
    }

    const double extentX = std::max(0.05, maxX - minX);
    const double extentY = std::max(0.05, maxY - minY);
    const double areaResolution = std::sqrt((extentX * extentY) / (16.0 * 1024.0 * 1024.0));
    const double resolution = std::max({0.05, extentX / 8192.0, extentY / 8192.0, areaResolution});
    const int imageWidth = std::max(1, static_cast<int>(std::ceil(extentX / resolution)) + 1);
    const int imageHeight = std::max(1, static_cast<int>(std::ceil(extentY / resolution)) + 1);
    QImage preview(imageWidth, imageHeight, QImage::Format_ARGB32);
    if (preview.isNull()) {
        if (mappedData) file.unmap(mappedData);
        if (error) *error = tr("无法为 PCD 地图分配预览图像");
        return false;
    }
    preview.fill(Qt::transparent);
    const double topY = maxY + resolution * 1e-6;
    const QRgb pointColor = qRgba(45, 125, 190, 215);
    const bool rendered = scanCoordinates([&](double x, double y) {
        const int col = qBound(0, static_cast<int>((x - minX) / resolution), imageWidth - 1);
        const int row = qBound(0, static_cast<int>((topY - y) / resolution), imageHeight - 1);
        auto *pixels = reinterpret_cast<QRgb *>(preview.scanLine(row));
        pixels[col] = pointColor;
        if (col + 1 < imageWidth) pixels[col + 1] = pointColor;
        if (row + 1 < imageHeight)
            reinterpret_cast<QRgb *>(preview.scanLine(row + 1))[col] = pointColor;
        return true;
    });
    if (mappedData) file.unmap(mappedData);
    if (!rendered) {
        if (error) *error = tr("PCD 点数据读取不完整");
        return false;
    }

    clearNavigationGoalMarker();
    pgm_.reset();
    yaml_ = RosMapYaml{};
    mask_.clear();
    mapCache_ = QPixmap();
    maskCache_ = QPixmap();
    undoStackRaster_.clear();
    redoStackRaster_.clear();
    pcdImage_ = std::move(preview);
    pcdResolution_ = resolution;
    pcdMinX_ = minX;
    pcdMaxY_ = topY;
    rebuildScene();
    emit operationLogged(tr("已加载 PCD 俯视预览：%1 点，显示分辨率 %2 m/像素；按 map 坐标直接显示")
        .arg(header.points).arg(resolution, 0, 'f', 3));
    return true;
}

void MapEditorView::setShowPcd(bool on)
{
    showPcd_ = on;
    rebuildPcdItem();
}

void MapEditorView::setNavigationGoalMarker(double x, double y, double yawRadians)
{
    hasNavigationGoalMarker_ = true;
    navigationGoalX_ = x;
    navigationGoalY_ = y;
    navigationGoalYaw_ = yawRadians;
    updateNavigationGoalVisual();
}

void MapEditorView::clearNavigationGoalMarker()
{
    hasNavigationGoalMarker_ = false;
    navigationGoalDragging_ = false;
    if (navigationGoalArrow_) {
        scene()->removeItem(navigationGoalArrow_);
        delete navigationGoalArrow_;
        navigationGoalArrow_ = nullptr;
    }
}

bool MapEditorView::isStaticGridCellFree(double x, double y, QString *reason) const
{
    if (!pgm_) {
        if (reason) *reason = tr("未加载二维静态栅格地图");
        return false;
    }
    const int index = worldToPixelIdx(QPointF(x, y));
    if (index < 0) {
        if (reason) *reason = tr("目标超出二维静态栅格地图范围");
        return false;
    }
    if (mask_.size() == pgm_->pixelCount() && static_cast<quint8>(mask_[index]) <= 20) {
        if (reason) *reason = tr("目标位于禁行遮罩内");
        return false;
    }
    const double gray = static_cast<double>(pgm_->pixels[static_cast<size_t>(index)]) /
                        std::max(1, pgm_->maxval);
    const double occupancy = yaml_.negate ? gray : 1.0 - gray;
    const double freeThreshold = yaml_.freeThresh;
    const double occupiedThreshold = yaml_.occupiedThresh;
    if (occupancy >= occupiedThreshold) {
        if (reason) *reason = tr("目标位于静态地图占据格内");
        return false;
    }
    if (occupancy >= freeThreshold) {
        if (reason) *reason = tr("目标位于静态地图未知格内");
        return false;
    }
    return true;
}

bool MapEditorView::isLiveGridCellFree(double x, double y, QString *reason) const
{
    if (liveMapImage_.isNull() || liveMapResolution_ <= 0.0) {
        if (reason) *reason = tr("没有可用的实时 OccupancyGrid");
        return false;
    }
    const double dx = x - liveMapOriginX_;
    const double dy = y - liveMapOriginY_;
    const double c = std::cos(liveMapOriginYaw_);
    const double s = std::sin(liveMapOriginYaw_);
    const double u = c * dx + s * dy;
    const double v = -s * dx + c * dy;
    const int col = static_cast<int>(std::floor(u / liveMapResolution_));
    const int rowFromBottom = static_cast<int>(std::floor(v / liveMapResolution_));
    const int row = liveMapImage_.height() - 1 - rowFromBottom;
    if (col < 0 || col >= liveMapImage_.width() || row < 0 || row >= liveMapImage_.height()) {
        if (reason) *reason = tr("目标超出实时 OccupancyGrid 范围");
        return false;
    }
    if (qGray(liveMapImage_.pixel(col, row)) != 255) {
        if (reason) *reason = qGray(liveMapImage_.pixel(col, row)) == 150
            ? tr("目标位于实时栅格未知格内") : tr("目标不在实时栅格确认的自由格内");
        return false;
    }
    return true;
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
    pcdPixmapItem_ = nullptr;
    navigationGoalArrow_ = nullptr;
    rasterPreviewItem_ = nullptr;
    measureClearTimer_.stop();
    measureDragging_ = false;
    navigationGoalDragging_ = false;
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
    rebuildPcdItem();
    updateNavigationGoalVisual();
}

void MapEditorView::setLiveOccupancyMap(const QImage &image, double resolution, double originX,
                                        double originY, double originYaw)
{
    liveMapImage_ = image;
    liveMapResolution_ = resolution;
    liveMapOriginX_ = originX;
    liveMapOriginY_ = originY;
    liveMapOriginYaw_ = originYaw;
    rebuildLiveOverlay();
    if (!liveMapAutoFitDone_)
        QTimer::singleShot(0, this, &MapEditorView::fitLiveMap);
}

void MapEditorView::fitLiveMap()
{
    if (liveMapAutoFitDone_ || liveMapImage_.isNull() || liveMapResolution_ <= 0.0)
        return;

    const double worldWidth = liveMapImage_.width() * liveMapResolution_;
    const double worldHeight = liveMapImage_.height() * liveMapResolution_;
    const QTransform transform = mapImageTransform(
        liveMapOriginX_, liveMapOriginY_, liveMapOriginYaw_, worldWidth, worldHeight,
        liveMapImage_.width(), liveMapImage_.height(), kScale);
    const QRectF mapBounds = transform.mapRect(
        QRectF(0.0, 0.0, liveMapImage_.width(), liveMapImage_.height()));
    const double margin = std::max(kScale, std::max(worldWidth, worldHeight) * kScale * 0.05);
    fitInView(mapBounds.adjusted(-margin, -margin, margin, margin), Qt::KeepAspectRatio);
    liveMapAutoFitDone_ = true;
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

void MapEditorView::updateNavigationGoalVisual()
{
    if (!navigationGoalDragging_ && !hasNavigationGoalMarker_)
        return;
    if (!navigationGoalArrow_) {
        navigationGoalArrow_ = new QGraphicsPathItem;
        QPen pen(QColor(245, 95, 30), 3);
        pen.setCosmetic(true);
        navigationGoalArrow_->setPen(pen);
        navigationGoalArrow_->setBrush(QColor(245, 95, 30, 45));
        navigationGoalArrow_->setZValue(37);
        navigationGoalArrow_->setAcceptedMouseButtons(Qt::NoButton);
        scene()->addItem(navigationGoalArrow_);
    }
    const QPointF start = navigationGoalDragging_
        ? navigationGoalAnchorScene_ : worldToScene(QPointF(navigationGoalX_, navigationGoalY_));
    const QPointF end = navigationGoalDragging_
        ? navigationGoalPreviewEndScene_
        : start + QPointF(0.85 * kScale * std::cos(navigationGoalYaw_),
                          0.85 * kScale * std::sin(navigationGoalYaw_));
    const QPointF delta = end - start;
    const double length = std::hypot(delta.x(), delta.y());
    QPainterPath path;
    path.addEllipse(start, 0.17 * kScale, 0.17 * kScale);
    if (length > 1.0) {
        const QPointF forward = delta / length;
        const QPointF side(-forward.y(), forward.x());
        path.moveTo(start);
        path.lineTo(end);
        path.moveTo(end - forward * 0.25 * kScale + side * 0.14 * kScale);
        path.lineTo(end);
        path.lineTo(end - forward * 0.25 * kScale - side * 0.14 * kScale);
    }
    navigationGoalArrow_->setPath(path);
}

void MapEditorView::rebuildPcdItem()
{
    if (pcdPixmapItem_) {
        scene()->removeItem(pcdPixmapItem_);
        delete pcdPixmapItem_;
        pcdPixmapItem_ = nullptr;
    }
    if (!showPcd_ || pcdImage_.isNull())
        return;
    pcdPixmapItem_ = scene()->addPixmap(QPixmap::fromImage(pcdImage_));
    pcdPixmapItem_->setPos(worldToScene(QPointF(pcdMinX_, pcdMaxY_)));
    pcdPixmapItem_->setTransform(QTransform::fromScale(pcdResolution_ * kScale,
                                                       -pcdResolution_ * kScale));
    pcdPixmapItem_->setZValue(-8);
    pcdPixmapItem_->setAcceptedMouseButtons(Qt::NoButton);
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
        liveMapItem_->setTransform(mapImageTransform(liveMapOriginX_, liveMapOriginY_, liveMapOriginYaw_,
            liveMapImage_.width() * liveMapResolution_, liveMapImage_.height() * liveMapResolution_,
            liveMapImage_.width(), liveMapImage_.height(), kScale));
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
    if (!liveRobotPoseValid_)
        return;

    const QPointF p = worldToScene(QPointF(liveRobotX_, liveRobotY_));
    const double radius = 0.22 * kScale;
    const double length = 0.55 * kScale;
    if (!liveRobotItem_ || !liveRobotHeading_) {
        QPen robotPen(QColor(220, 30, 30), 2);
        robotPen.setCosmetic(true);
        liveRobotItem_ = scene()->addEllipse(-radius, -radius, 2 * radius, 2 * radius,
                                             robotPen, QBrush(QColor(255, 70, 70, 180)));
        liveRobotItem_->setZValue(25);
        liveRobotItem_->setAcceptedMouseButtons(Qt::NoButton);
        liveRobotHeading_ = scene()->addLine(0, 0, 0, 0, robotPen);
        liveRobotHeading_->setZValue(26);
        liveRobotHeading_->setAcceptedMouseButtons(Qt::NoButton);
    }
    liveRobotItem_->setPos(p);
    liveRobotHeading_->setLine(0, 0, length * std::cos(liveRobotYaw_),
                               length * std::sin(liveRobotYaw_));
    liveRobotHeading_->setPos(p);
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
    if (event->key() == Qt::Key_Escape && tool_ == Tool::NavigationGoal) {
        setTool(Tool::Select);
        emit navigationGoalSelectionCanceled();
        event->accept();
        return;
    }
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
        if (!hasMapData()) {
            emit operationLogged(tr("请先导入 PCD/栅格地图或等待实时栅格地图"));
            event->accept();
            return;
        }
        initialPoseAnchorScene_ = sp;
        initialPoseDragging_ = true;
        updateInitialPoseVisual(sp, sp);
        event->accept();
        return;
    }

    if (tool_ == Tool::NavigationGoal && event->button() == Qt::LeftButton) {
        if (!hasMapData()) {
            emit operationLogged(tr("请先导入 PCD/栅格地图，或等待实时栅格地图"));
            event->accept();
            return;
        }
        setFocus(Qt::MouseFocusReason);
        navigationGoalAnchorScene_ = sp;
        navigationGoalPreviewEndScene_ = sp;
        const QPointF world = sceneToWorld(sp);
        navigationGoalX_ = world.x();
        navigationGoalY_ = world.y();
        navigationGoalYaw_ = 0.0;
        navigationGoalDragging_ = true;
        updateNavigationGoalVisual();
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

    if (tool_ == Tool::NavigationGoal && navigationGoalDragging_) {
        navigationGoalPreviewEndScene_ = mapToScene(event->pos());
        const QPointF delta = sceneToWorld(navigationGoalPreviewEndScene_ - navigationGoalAnchorScene_);
        if (std::hypot(delta.x(), delta.y()) > 0.05)
            navigationGoalYaw_ = std::atan2(delta.y(), delta.x());
        updateNavigationGoalVisual();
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
    if (tool_ == Tool::NavigationGoal && event->button() == Qt::LeftButton && navigationGoalDragging_) {
        navigationGoalDragging_ = false;
        navigationGoalPreviewEndScene_ = mapToScene(event->pos());
        const QPointF delta = sceneToWorld(navigationGoalPreviewEndScene_ - navigationGoalAnchorScene_);
        navigationGoalYaw_ = std::hypot(delta.x(), delta.y()) > 0.05
            ? std::atan2(delta.y(), delta.x()) : 0.0;
        const QPointF world = sceneToWorld(navigationGoalAnchorScene_);
        navigationGoalX_ = world.x();
        navigationGoalY_ = world.y();
        hasNavigationGoalMarker_ = true;
        updateNavigationGoalVisual();
        emit navigationGoalSelected(navigationGoalX_, navigationGoalY_, navigationGoalYaw_);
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
    const double yaw = yaml_.origin.size() >= 3 ? yaml_.origin[2] : 0.0;
    const int w = pgm_->width;
    const int h = pgm_->height;
    const double dx = worldPt.x() - ox;
    const double dy = worldPt.y() - oy;
    const double u = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double v = -std::sin(yaw) * dx + std::cos(yaw) * dy;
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
    const double yaw = yaml_.origin.size() >= 3 ? yaml_.origin[2] : 0.0;
    const int row = idx / w;
    const int col = idx % w;
    const double u = (col + 0.5) * res;
    const double v = (h - 1 - row + 0.5) * res;
    return QPointF(ox + std::cos(yaw) * u - std::sin(yaw) * v,
                   oy + std::sin(yaw) * u + std::cos(yaw) * v);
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
    const double yaw = yaml_.origin.size() >= 3 ? yaml_.origin[2] : 0.0;
    const double mapCos = std::cos(yaw);
    const double mapSin = std::sin(yaw);

    // 旧图四角的世界坐标
    auto worldToRotated = [&](double wx, double wy) {
        const double dx = wx - cx;
        const double dy = wy - cy;
        return QPointF(cx + dx * cosA - dy * sinA, cy + dx * sinA + dy * cosA);
    };

    auto localToWorld = [&](double u, double v) {
        return QPointF(ox + mapCos * u - mapSin * v,
                      oy + mapSin * u + mapCos * v);
    };
    QPointF corners[4] = {
        worldToRotated(localToWorld(0.0, 0.0).x(), localToWorld(0.0, 0.0).y()),
        worldToRotated(localToWorld(oldW * res, 0.0).x(), localToWorld(oldW * res, 0.0).y()),
        worldToRotated(localToWorld(oldW * res, oldH * res).x(), localToWorld(oldW * res, oldH * res).y()),
        worldToRotated(localToWorld(0.0, oldH * res).x(), localToWorld(0.0, oldH * res).y()),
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
            const double wy = newOy + (newH - 1 - nr + 0.5) * res;
            // 逆旋转到旧图世界坐标
            const double dx = wx - cx;
            const double dy = wy - cy;
            const double oldWx = cx + dx * invCos - dy * invSin;
            const double oldWy = cy + dx * invSin + dy * invCos;
            // 旧图像素索引
            const double oldDx = oldWx - ox;
            const double oldDy = oldWy - oy;
            const double oldU = mapCos * oldDx + mapSin * oldDy;
            const double oldV = -mapSin * oldDx + mapCos * oldDy;
            const int oc = static_cast<int>(std::floor(oldU / res));
            const int or_ = oldH - 1 - static_cast<int>(std::floor(oldV / res));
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

    yaml_.origin = {newOx, newOy, 0.0};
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
    const double yaw = yaml_.origin.size() >= 3 ? yaml_.origin[2] : 0.0;

    // 地图世界范围：左下 (ox, oy)，右上 (ox + w*res, oy + h*res)
    const double worldW = pgm_->width * res;
    const double worldH = pgm_->height * res;

    if (showRaster_ && !mapCache_.isNull()) {
        rasterPixmapItem_ = new QGraphicsPixmapItem(mapCache_);
        rasterPixmapItem_->setTransform(mapImageTransform(ox, oy, yaw, worldW, worldH,
            mapCache_.width(), mapCache_.height(), kScale));
        rasterPixmapItem_->setZValue(-10);
        scene()->addItem(rasterPixmapItem_);
    }

    if (showMask_ && !maskCache_.isNull()) {
        maskPixmapItem_ = new QGraphicsPixmapItem(maskCache_);
        maskPixmapItem_->setTransform(mapImageTransform(ox, oy, yaw, worldW, worldH,
            maskCache_.width(), maskCache_.height(), kScale));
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
