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
// A change in the reported origin alone is not proof that the FCU
// has rebased its local position. Compare both hypotheses in navigation ENU
// against the last accepted pose. Require a clear improvement and physical
// continuity, rather than treating a new gp_origin as a position measurement.
inline bool confirms_origin_change(
  const GpsRebase & active, const GpsRebase & candidate,
  const EnuPoint & previous_raw, const EnuPoint & current_raw,
  double max_motion_m)
{
  const auto previous = active.apply(previous_raw);
  const auto old_pose = active.apply(current_raw);
  const auto new_pose = candidate.apply(current_raw);
  const auto distance = [](const EnuPoint & a, const EnuPoint & b) {
      return std::hypot(std::hypot(a.east - b.east, a.north - b.north), a.up - b.up);
    };
  const double old_error = distance(old_pose, previous);
  const double new_error = distance(new_pose, previous);
  return new_error <= max_motion_m && old_error > max_motion_m &&
         old_error - new_error > 0.05;
}
// For a late origin report (raw odom may have already switched), a fresh
// global fix can corroborate which horizontal origin fits. Never use its
// altitude: FCU local vertical origin need not match global altitude.
inline bool gps_supports_origin_change(
  const GpsRebase & active, const GpsRebase & candidate,
  const EnuPoint & raw, const EnuPoint & global, double sigma_m)
{
  if (!std::isfinite(sigma_m) || sigma_m <= 0.0) {return false;}
  const auto old_pose = active.apply(raw);
  const auto new_pose = candidate.apply(raw);
  const double old_error = std::hypot(old_pose.east - global.east, old_pose.north - global.north);
  const double new_error = std::hypot(new_pose.east - global.east, new_pose.north - global.north);
  const double tolerance = std::max(0.5, 2.0 * sigma_m);
  return new_error <= tolerance && old_error > tolerance &&
         old_error - new_error > tolerance;
}
}  // namespace nav2_input_bridge
#endif
