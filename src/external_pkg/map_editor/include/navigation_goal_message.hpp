#pragma once

#include <QString>
#include <QByteArray>
#include <QRegularExpression>
#include <QtGlobal>

#include <cmath>

inline QString navigationGoalActionEndpoint(QString robotNamespace)
{
    robotNamespace = robotNamespace.trimmed();
    while (robotNamespace.startsWith(QLatin1Char('/'))) robotNamespace.remove(0, 1);
    while (robotNamespace.endsWith(QLatin1Char('/'))) robotNamespace.chop(1);
    return (robotNamespace.isEmpty() ? QString() : QStringLiteral("/") + robotNamespace) +
           QStringLiteral("/navigate_to_pose");
}

inline QString navigationGoalActionPayload(const QString &mapFrame,
                                           double x, double y, double z, double yawRadians)
{
    return QStringLiteral(
        "{pose: {header: {frame_id: '%1'}, pose: {position: {x: %2, y: %3, z: %4}, "
        "orientation: {x: 0.0, y: 0.0, z: %5, w: %6}}}}")
        .arg(mapFrame).arg(x, 0, 'g', 17).arg(y, 0, 'g', 17).arg(z, 0, 'g', 17)
        .arg(std::sin(yawRadians / 2.0), 0, 'g', 17)
        .arg(std::cos(yawRadians / 2.0), 0, 'g', 17);
}

inline bool navigationLocalizationFresh(const QString &receivedFrame, const QString &expectedFrame,
                                        qint64 receivedAtMs, qint64 nowMs)
{
    return receivedFrame == expectedFrame && receivedAtMs > 0 && nowMs >= receivedAtMs &&
           nowMs - receivedAtMs <= 2000;
}

inline bool navigationActionHasServer(const QString &actionInfo)
{
    static const QRegularExpression servers(QStringLiteral(R"(Action servers:\s*([0-9]+))"),
                                            QRegularExpression::CaseInsensitiveOption);
    const auto match = servers.match(actionInfo);
    return match.hasMatch() && match.captured(1).toInt() > 0;
}

enum class NavigationCellState { Free, SoftInflated, Outside, Unknown, Occupied, Invalid };

inline NavigationCellState checkNavigationOccupancyCell(const QByteArray &data,
                                                        int width, int height, double resolution,
                                                        double originX, double originY, double originYaw,
                                                        double x, double y)
{
    if (width <= 0 || height <= 0 || resolution <= 0.0 ||
        static_cast<qint64>(width) * height != data.size())
        return NavigationCellState::Invalid;
    const double dx = x - originX;
    const double dy = y - originY;
    const double c = std::cos(originYaw);
    const double s = std::sin(originYaw);
    const int col = static_cast<int>(std::floor((c * dx + s * dy) / resolution));
    const int row = static_cast<int>(std::floor((-s * dx + c * dy) / resolution));
    if (col < 0 || col >= width || row < 0 || row >= height)
        return NavigationCellState::Outside;
    const int value = static_cast<signed char>(data[row * width + col]);
    if (value < 0) return NavigationCellState::Unknown;
    // Nav2 Costmap2DPublisher maps raw costs 1..252 to OccupancyGrid 1..98,
    // inscribed cost 253 to 99, lethal cost 254 to 100, and unknown to -1.
    // Soft inflation is a path preference, not a hard goal rejection.
    if (value >= 99) return NavigationCellState::Occupied;
    return value == 0 ? NavigationCellState::Free : NavigationCellState::SoftInflated;
}

// Admission is deliberately weaker than path feasibility. Unknown is sent to
// the planner; only its runtime allow_unknown policy decides reachability.
inline bool navigationGoalCellMaySubmit(NavigationCellState state)
{
    return state == NavigationCellState::Free || state == NavigationCellState::SoftInflated ||
           state == NavigationCellState::Unknown;
}
