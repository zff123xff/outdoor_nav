#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

// The quality proxy uses local perturbations at the IMU origin in map axes:
// [delta position (m), rotation_scale * delta rotation (rad)].
// Attenuate the innovation, never the absolute pose, in these same axes.
inline Eigen::Isometry3d attenuate_geometry_correction(
    const Eigen::Isometry3d &prior, const Eigen::Isometry3d &matched,
    const Eigen::Matrix<double, 6, 6> &basis,
    const Eigen::Matrix<double, 6, 1> &eigenvalues,
    double rotation_scale, double full_weight_ratio)
{
  const Eigen::AngleAxisd delta(matched.rotation() * prior.rotation().transpose());
  Eigen::Matrix<double, 6, 1> innovation;
  innovation.head<3>() = matched.translation() - prior.translation();
  innovation.tail<3>() = rotation_scale * delta.angle() * delta.axis();
  const double max_value = eigenvalues.maxCoeff();
  const Eigen::Matrix<double, 6, 1> weights =
      (eigenvalues / (max_value * full_weight_ratio)).cwiseMax(0.).cwiseMin(1.);
  innovation = (basis * weights.asDiagonal() * basis.transpose() * innovation).eval();
  Eigen::Isometry3d result = prior;
  result.translation() += innovation.head<3>();
  const Eigen::Vector3d angle = innovation.tail<3>() / rotation_scale;
  if (angle.norm() > 1e-12)
    result.linear() = Eigen::AngleAxisd(angle.norm(), angle.normalized()).toRotationMatrix() * prior.rotation();
  return result;
}

// Engineering covariance proxy at the matched IMU, in map axes. The spectrum
// describes relative observability, not a calibrated inverse covariance.
// Invert the same relative information weights used for the correction.
// The caller has already gated support, residual and geometry at commit.
inline Eigen::Matrix<double, 6, 6> ndt_anchor_covariance(
    const Eigen::Matrix<double, 6, 6> &basis,
    const Eigen::Matrix<double, 6, 1> &eigenvalues,
    double rotation_scale, double full_weight_ratio,
    double robust_rmse, double support_ratio)
{
  const double variance = std::pow(std::max(robust_rmse, 0.01), 2) / support_ratio;
  const double threshold = eigenvalues.maxCoeff() * full_weight_ratio;
  const Eigen::Matrix<double, 6, 1> variances =
      (eigenvalues.cwiseMin(threshold).cwiseInverse() * (threshold * variance)).eval();
  // Undo the metric rotation scaling, including translation/rotation cross terms.
  Eigen::Matrix<double, 6, 6> axes = basis;
  axes.bottomRows<3>() /= rotation_scale;
  return axes * variances.asDiagonal() * axes.transpose();
}
