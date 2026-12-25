#ifndef NAV2_INPUT_BRIDGE__GPS_REBASE_HPP_
#define NAV2_INPUT_BRIDGE__GPS_REBASE_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nav2_input_bridge
{
struct GpsReference
{
  double latitude, longitude, altitude;
  bool valid() const
  {
    return std::isfinite(latitude) && std::isfinite(longitude) &&
           std::isfinite(altitude) && std::abs(latitude) <= 90.0 &&
           std::abs(longitude) <= 180.0;
  }
};
struct EnuPoint {double east, north, up;};

// Existing navigation goal projection: spherical azimuthal equidistant
// horizontal coordinates, ellipsoid height difference (not ECEF tangent Z).
inline EnuPoint project_gps(const GpsReference & point, const GpsReference & origin)
{
  constexpr double rad = 3.14159265358979323846 / 180.0;
  constexpr double radius = 6378137.0;
  const double lat = point.latitude * rad, lat0 = origin.latitude * rad;
  const double dlon = (point.longitude - origin.longitude) * rad;
  const double e = std::cos(lat) * std::sin(dlon);
  const double n = std::cos(lat0) * std::sin(lat) -
    std::sin(lat0) * std::cos(lat) * std::cos(dlon);
  const double dot = std::sin(lat0) * std::sin(lat) +
    std::cos(lat0) * std::cos(lat) * std::cos(dlon);
  const double s = std::hypot(e, n);
  const double c = std::atan2(s, dot);
  const double scale = s > 1e-12 ? radius * c / s : radius;
  return {e * scale, n * scale, point.altitude - origin.altitude};
}

// Rigid horizontal alignment of the two local navigation grids. The line
// joining their origins determines grid convergence; keep gravity-aligned Z.
// This is a local approximation for FCU odometry, not a new GPS measurement.
struct GpsRebase
{
  EnuPoint translation;
  double yaw;

  static GpsRebase between(const GpsReference & source, const GpsReference & target)
  {
    if (!source.valid() || !target.valid()) {
      throw std::invalid_argument("Invalid GPS reference");
    }
    const auto t = project_gps(source, target);
    const auto reverse = project_gps(target, source);
    // Do not reject a reference based on separation alone. The rigid
    // alignment remains a local approximation, with increasing distortion
    // over large distances; it is not a global geodetic transform.
    double yaw = 0.0;
    if (std::hypot(t.east, t.north) > 1e-6) {
      yaw = std::atan2(-t.north, -t.east) - std::atan2(reverse.north, reverse.east);
      yaw = std::atan2(std::sin(yaw), std::cos(yaw));
    }
    return {t, yaw};
  }

  EnuPoint apply(const EnuPoint & point) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {translation.east + c * point.east - s * point.north,
      translation.north + s * point.east + c * point.north,
      translation.up + point.up};
  }
};
}  // namespace nav2_input_bridge
#endif
