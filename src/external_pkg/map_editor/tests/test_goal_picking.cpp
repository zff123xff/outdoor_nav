#include "MapEditorView.hpp"
#include "navigation_goal_message.hpp"

#include <QApplication>
#include <QFile>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QScrollBar>
#include <QTemporaryDir>
#include <QtEndian>

#include <cmath>
#include <cstring>
#include <iostream>

namespace {

constexpr double kSceneScale = 40.0;

bool require(bool condition, const char *message)
{
    if (!condition)
        std::cerr << "FAIL: " << message << '\n';
    return condition;
}

bool writeAsciiPcd(const QString &path)
{
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) return false;
    file.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
               "COUNT 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n"
               "-1.0 -1.0 0\n0.5 0.25 0\n1.0 1.0 0\n");
    return true;
}

bool writeBinaryPcd(const QString &path)
{
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly)) return false;
    file.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
               "COUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n");
    const float points[2][3]{{-2.0f, -2.0f, 0.0f}, {2.0f, 2.0f, 0.0f}};
    for (const auto &point : points) {
        for (float value : point) {
            quint32 bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            bits = qToLittleEndian(bits);
            file.write(reinterpret_cast<const char *>(&bits), sizeof(bits));
        }
    }
    return true;
}

bool writeCompressedLiteralPcd(const QString &path)
{
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly)) return false;
    file.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
               "COUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary_compressed\n");
    const quint32 compressedSize = qToLittleEndian<quint32>(25);
    const quint32 uncompressedSize = qToLittleEndian<quint32>(24);
    file.write(reinterpret_cast<const char *>(&compressedSize), sizeof(compressedSize));
    file.write(reinterpret_cast<const char *>(&uncompressedSize), sizeof(uncompressedSize));
    const char literalControl = 23; // LZF literal run of 24 bytes.
    file.write(&literalControl, 1);
    const float soaPoints[6]{-3.0f, 3.0f, -4.0f, 4.0f, 0.0f, 0.0f};
    for (float value : soaPoints) {
        quint32 bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        bits = qToLittleEndian(bits);
        file.write(reinterpret_cast<const char *>(&bits), sizeof(bits));
    }
    return true;
}

bool writeGrid(const QString &directory, QString *yamlPath)
{
    QFile image(directory + QStringLiteral("/free.pgm"));
    if (!image.open(QIODevice::WriteOnly)) return false;
    image.write("P5\n8 8\n255\n");
    image.write(QByteArray(64, static_cast<char>(255)));
    image.close();
    *yamlPath = directory + QStringLiteral("/map.yaml");
    QFile yaml(*yamlPath);
    if (!yaml.open(QIODevice::WriteOnly | QIODevice::Text)) return false;
    yaml.write("image: free.pgm\nresolution: 1.0\norigin: [-4, -4, 0]\n"
               "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n");
    return true;
}

struct Pick {
    double x = 0;
    double y = 0;
    double yaw = 0;
    int count = 0;
};

Pick pickAt(MapEditorView &view, double x, double y, double yaw)
{
    Pick picked;
    const auto connection = QObject::connect(&view, &MapEditorView::navigationGoalSelected, &view,
                     [&picked](double px, double py, double pyaw) {
        picked.x = px;
        picked.y = py;
        picked.yaw = pyaw;
        ++picked.count;
    });
    view.setTool(MapEditorView::Tool::NavigationGoal);
    const QPoint start = view.mapFromScene(QPointF(x * kSceneScale, y * kSceneScale));
    const QPoint end = view.mapFromScene(QPointF((x + 0.9 * std::cos(yaw)) * kSceneScale,
                                                  (y + 0.9 * std::sin(yaw)) * kSceneScale));
    QMouseEvent press(QEvent::MouseButtonPress, QPointF(start), Qt::LeftButton,
                      Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(view.viewport(), &press);
    QMouseEvent move(QEvent::MouseMove, QPointF(end), Qt::NoButton,
                     Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(view.viewport(), &move);
    QMouseEvent release(QEvent::MouseButtonRelease, QPointF(end), Qt::LeftButton,
                        Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(view.viewport(), &release);
    QObject::disconnect(connection);
    return picked;
}

} // namespace

int main(int argc, char **argv)
{
    QApplication app(argc, argv);
    QTemporaryDir temp;
    if (!require(temp.isValid(), "temporary directory")) return 1;
    const QString asciiPcd = temp.filePath(QStringLiteral("test_ascii.pcd"));
    const QString binaryPcd = temp.filePath(QStringLiteral("test_binary.pcd"));
    const QString compressedPcd = temp.filePath(QStringLiteral("test_compressed.pcd"));
    if (!require(writeAsciiPcd(asciiPcd), "write ASCII PCD") ||
        !require(writeBinaryPcd(binaryPcd), "write binary PCD") ||
        !require(writeCompressedLiteralPcd(compressedPcd), "write binary_compressed PCD")) return 1;

    MapEditorView view;
    view.resize(800, 600);
    view.show();
    app.processEvents();
    QString error;
    if (!require(view.loadPcdMap(asciiPcd, &error), "load ASCII PCD")) {
        std::cerr << error.toStdString() << '\n';
        return 1;
    }
    if (!require(view.hasPcdMap() && view.hasMapData() && !view.hasStaticGrid(),
                 "PCD works without an OccupancyGrid")) return 1;

    const double knownX = 0.5;
    const double knownY = 0.25;
    view.centerOn(QPointF(knownX * kSceneScale, knownY * kSceneScale));
    app.processEvents();
    const QPoint sourcePixel = view.mapFromScene(QPointF(knownX * kSceneScale, knownY * kSceneScale));
    const QPoint yawPixel = view.mapFromScene(QPointF((knownX + 0.9 * std::cos(0.65)) * kSceneScale,
                                                       (knownY + 0.9 * std::sin(0.65)) * kSceneScale));
    const QPointF expectedStart = view.mapToScene(sourcePixel);
    const QPointF expectedEnd = view.mapToScene(yawPixel);
    const Pick first = pickAt(view, knownX, knownY, 0.65);
    const double expectedYaw = std::atan2(expectedEnd.y() - expectedStart.y(),
                                          expectedEnd.x() - expectedStart.x());
    if (!require(first.count == 1, "one release produces one navigation goal") ||
        !require(std::abs(first.x - expectedStart.x() / kSceneScale) < 1e-9 &&
                 std::abs(first.y - expectedStart.y() / kSceneScale) < 1e-9,
                 "known map coordinate survives scene/screen conversion") ||
        !require(std::abs(first.yaw - expectedYaw) < 1e-9,
                 "drag direction produces map-frame yaw") ||
        !require(std::abs(first.x - knownX) < 0.04 && std::abs(first.y - knownY) < 0.04,
                 "screen quantization remains below one-pixel map tolerance")) return 1;

    const Pick betweenCloudPoints = pickAt(view, 0.0, 0.0, 0.0);
    if (!require(betweenCloudPoints.count == 1 && std::isfinite(betweenCloudPoints.x) &&
                 std::isfinite(betweenCloudPoints.y),
                 "PCD picking does not require a point hit")) return 1;

    view.zoomIn();
    view.horizontalScrollBar()->setValue(view.horizontalScrollBar()->value() + 37);
    view.verticalScrollBar()->setValue(view.verticalScrollBar()->value() - 23);
    app.processEvents();
    const QPointF cameraCenterWorld = view.mapToScene(view.viewport()->rect().center()) / kSceneScale;
    const Pick afterCameraMove = pickAt(view, cameraCenterWorld.x(), cameraCenterWorld.y(), -1.1);
    if (!require(afterCameraMove.count == 1 &&
                 std::isfinite(afterCameraMove.x) && std::isfinite(afterCameraMove.y) &&
                 std::abs(afterCameraMove.yaw + 1.1) < 0.04,
                 "zoom and pan preserve world position and yaw mapping")) return 1;

    QString yamlPath;
    if (!require(writeGrid(temp.path(), &yamlPath), "write free static grid") ||
        !require(view.loadRasterMap(yamlPath, &error), "load static grid alongside PCD")) {
        std::cerr << error.toStdString() << '\n';
        return 1;
    }
    view.setShowPcd(false);
    view.setShowRaster(true);
    const Pick withGridOnly = pickAt(view, cameraCenterWorld.x(), cameraCenterWorld.y(), -1.1);
    if (!require(withGridOnly.count == 1 &&
                 std::abs(withGridOnly.x - afterCameraMove.x) < 1e-9 &&
                 std::abs(withGridOnly.y - afterCameraMove.y) < 1e-9 &&
                 std::abs(withGridOnly.yaw - afterCameraMove.yaw) < 1e-9,
                 "PCD and raster display modes select the same map coordinates") ||
        !require(view.isStaticGridCellFree(0.5, 0.25), "known free map cell passes static-grid check") ||
        !require(!view.isStaticGridCellFree(10.0, 10.0), "outside grid is rejected")) return 1;

    QFile rotatedYaml(yamlPath);
    if (!require(rotatedYaml.open(QIODevice::WriteOnly | QIODevice::Text), "open rotated grid yaml")) return 1;
    rotatedYaml.write("image: free.pgm\nresolution: 1.0\norigin: [0, 0, 1.5707963267948966]\n"
                      "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n");
    rotatedYaml.close();
    if (!require(view.loadRasterMap(yamlPath, &error), "load rotated-origin grid") ||
        !require(view.worldToPixelIdx(QPointF(-1.5, 2.5)) == 50,
                 "rotated map origin maps world coordinates to the correct cell") ||
        !require(QLineF(view.pixelIdxToWorld(50), QPointF(-1.5, 2.5)).length() < 1e-9,
                 "rotated grid cell center maps back to the same world coordinate")) {
        std::cerr << error.toStdString() << '\n';
        return 1;
    }

    int initialPoseSignals = 0;
    QObject::connect(&view, &MapEditorView::initialPoseSelected, &view,
                     [&initialPoseSignals](double, double, double) { ++initialPoseSignals; });
    int canceled = 0;
    QObject::connect(&view, &MapEditorView::navigationGoalSelectionCanceled, &view,
                     [&canceled] { ++canceled; });
    view.setTool(MapEditorView::Tool::NavigationGoal);
    QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(&view, &escape);
    if (!require(view.tool() == MapEditorView::Tool::Select && canceled == 1,
                 "Escape exits the goal tool") ||
        !require(initialPoseSignals == 0, "navigation goal tool never emits initialpose selection")) return 1;

    if (!require(view.loadPcdMap(binaryPcd, &error), "load binary PCD")) {
        std::cerr << error.toStdString() << '\n';
        return 1;
    }
    if (!require(view.loadPcdMap(compressedPcd, &error), "load binary_compressed PCD")) {
        std::cerr << error.toStdString() << '\n';
        return 1;
    }

    const QString endpoint = navigationGoalActionEndpoint(QStringLiteral("/robot_1/"));
    const double sentYaw = 1.2;
    const QString payload = navigationGoalActionPayload(QStringLiteral("robot_1/map"),
        1.25, -2.5, 0.5, sentYaw);
    if (!require(endpoint == QLatin1String("/robot_1/navigate_to_pose"),
                 "goal action endpoint uses the selected namespace") ||
        !require(payload.contains(QLatin1String("frame_id: 'robot_1/map'")) &&
                 payload.contains(QLatin1String("x: 1.25")) &&
                 payload.contains(QLatin1String("y: -2.5")) &&
                 payload.contains(QLatin1String("z: 0.5")) &&
                 payload.contains(QString::number(std::sin(sentYaw / 2.0), 'g', 17)) &&
                 payload.contains(QString::number(std::cos(sentYaw / 2.0), 'g', 17)),
                 "NavigateToPose payload keeps map coordinates and yaw quaternion")) return 1;
    if (!require(navigationLocalizationFresh(QStringLiteral("robot_1/map"),
                 QStringLiteral("robot_1/map"), 1000, 2500),
                 "fresh selected-robot localization passes the gate") ||
        !require(!navigationLocalizationFresh(QStringLiteral("robot_2/map"),
                 QStringLiteral("robot_1/map"), 1000, 1500),
                 "another robot namespace cannot satisfy localization gate") ||
        !require(!navigationLocalizationFresh(QStringLiteral("robot_1/map"),
                 QStringLiteral("robot_1/map"), 1000, 4001),
                 "stale localization cannot satisfy the gate") ||
        !require(navigationActionHasServer(QStringLiteral("Action servers: 1\n")) &&
                 !navigationActionHasServer(QStringLiteral("Action servers: 0\n")) &&
                 !navigationActionHasServer(QStringLiteral("action not discovered")),
                 "missing navigation action server fails readiness check")) return 1;

    QByteArray costmap(4, static_cast<char>(0));
    costmap[1] = static_cast<char>(-1);
    costmap[2] = static_cast<char>(65);
    if (!require(checkNavigationOccupancyCell(costmap, 2, 2, 1.0, 1.0, 2.0, 0.0,
                 1.5, 2.5) == NavigationCellState::Free,
                 "confirmed free costmap cell passes") ||
        !require(checkNavigationOccupancyCell(costmap, 2, 2, 1.0, 1.0, 2.0, 0.0,
                 2.5, 2.5) == NavigationCellState::Unknown,
                 "unknown costmap cell is classified separately") ||
        !require(checkNavigationOccupancyCell(costmap, 2, 2, 1.0, 1.0, 2.0, 0.0,
                 1.5, 3.5) == NavigationCellState::SoftInflated,
                 "soft inflation cost 65 remains traversable") ||
        !require((costmap[2] = static_cast<char>(98),
                 checkNavigationOccupancyCell(costmap, 2, 2, 1.0, 1.0, 2.0, 0.0,
                 1.5, 3.5) == NavigationCellState::SoftInflated),
                 "maximum soft inflation cost 98 remains traversable") ||
        !require((costmap[2] = static_cast<char>(99),
                 checkNavigationOccupancyCell(costmap, 2, 2, 1.0, 1.0, 2.0, 0.0,
                 1.5, 3.5) == NavigationCellState::Occupied),
                 "inscribed collision cost 99 is rejected") ||
        !require((costmap[2] = static_cast<char>(100),
                 checkNavigationOccupancyCell(costmap, 2, 2, 1.0, 1.0, 2.0, 0.0,
                 1.5, 3.5) == NavigationCellState::Occupied),
                 "lethal cost 100 is rejected") ||
        !require(checkNavigationOccupancyCell(costmap, 2, 2, 1.0, 1.0, 2.0, 0.0,
                 4.0, 2.5) == NavigationCellState::Outside,
                 "out-of-map goal is rejected")) return 1;
    if (!require(navigationGoalCellMaySubmit(NavigationCellState::Free) &&
                 navigationGoalCellMaySubmit(NavigationCellState::SoftInflated) &&
                 navigationGoalCellMaySubmit(NavigationCellState::Unknown),
                 "free, soft and unknown goals are submitted to planner") ||
        !require(!navigationGoalCellMaySubmit(NavigationCellState::Occupied) &&
                 !navigationGoalCellMaySubmit(NavigationCellState::Outside) &&
                 !navigationGoalCellMaySubmit(NavigationCellState::Invalid),
                 "hard obstacles, map bounds and invalid fresh snapshots remain blocked")) return 1;
    std::cout << "PASS: PCD picking, drag yaw, camera transform, grid parity, validation and Escape\n";
    return 0;
}
