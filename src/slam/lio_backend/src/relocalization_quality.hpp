#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid_covariance.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include <pcl/search/kdtree.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

enum class MatchConfidence { INVALID, LOW, ACCEPTABLE, HIGH };

struct MatchQuality {
  size_t source_points = 0;
  size_t matched_points = 0;
  size_t inlier_points = 0;
  size_t voxel_supported_points = 0;
  size_t effective_supported_points = 0;
  double fitness = std::numeric_limits<double>::quiet_NaN();
  double full_rmse = std::numeric_limits<double>::quiet_NaN();
  // Online localization uses capped squared distances; raw fitness is diagnostic.
  double robust_mse = std::numeric_limits<double>::quiet_NaN();
  double robust_rmse = std::numeric_limits<double>::quiet_NaN();
  double inlier_rmse = std::numeric_limits<double>::quiet_NaN();
  double overlap_ratio = std::numeric_limits<double>::quiet_NaN();
  double voxel_support_ratio = std::numeric_limits<double>::quiet_NaN();
  // Effective support: at least one usable NDT cell with weight >= configured cutoff.
  double support_ratio = std::numeric_limits<double>::quiet_NaN();
  // lambda_min / lambda_max of the scaled, PSD geometry proxy. Larger is better.
  double geometry_condition = std::numeric_limits<double>::quiet_NaN();
  double geometry_min_eigenvalue = std::numeric_limits<double>::quiet_NaN();
  double geometry_max_eigenvalue = std::numeric_limits<double>::quiet_NaN();
  Eigen::Matrix<double, 6, 6> geometry_basis = Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::Matrix<double, 6, 1> geometry_eigenvalues = Eigen::Matrix<double, 6, 1>::Zero();
  bool support_available = false;
  bool geometry_available = false;
  MatchConfidence confidence = MatchConfidence::INVALID;
  std::string reason;
};

struct MatchQualityThresholds {
  // Values supplied by the owning ROS parameter profile, not this header.
  double overlap_distance_m = std::numeric_limits<double>::quiet_NaN();
  double min_overlap_ratio = std::numeric_limits<double>::quiet_NaN();
  double max_inlier_rmse_m = std::numeric_limits<double>::quiet_NaN();
  double max_full_rmse_m = std::numeric_limits<double>::quiet_NaN();
  double high_overlap_ratio = std::numeric_limits<double>::quiet_NaN();
  double high_inlier_rmse_m = std::numeric_limits<double>::quiet_NaN();
  double high_full_rmse_m = std::numeric_limits<double>::quiet_NaN();
  // Explicit online thresholds, independent of legacy raw full-cloud limits.
  double robust_distance_cap_m = 1.0;
  double max_robust_rmse_m = 0.50;
  double high_robust_rmse_m = 0.35;
  double min_geometry_eigenvalue_ratio = 0.001;
  size_t min_source_points = 0;
  size_t min_target_points = 0;
  double min_ndt_weight = std::numeric_limits<double>::quiet_NaN();
  double min_ndt_support_ratio = std::numeric_limits<double>::quiet_NaN();
  double high_ndt_support_ratio = std::numeric_limits<double>::quiet_NaN();
  double geometry_rotation_scale_m = std::numeric_limits<double>::quiet_NaN();
  double high_geometry_eigenvalue_ratio = std::numeric_limits<double>::quiet_NaN();
};

// PCL 1.12.1: expose only const access to the target distributions actually used
// by NDT. This does not change computeTransformation or create another grid.
// Like the underlying NDT, use this object exclusively on the matcher worker.
template<class PointT>
class QualityNdt : public pcl::NormalDistributionsTransform<PointT, PointT> {
public:
  using Grid = pcl::VoxelGridCovariance<PointT>;
  const Grid &quality_target_cells() const { return this->target_cells_; }
  bool has_quality_target_cells() {
    const auto centroids = this->target_cells_.getCentroids();
    return centroids && !centroids->empty();
  }
  double quality_gauss_d2() const { return this->gauss_d2_; }
};

namespace relocalization_quality_detail {
inline bool positive(double v) { return std::isfinite(v) && v > 0.0; }
inline bool ratio(double v) { return std::isfinite(v) && v >= 0.0 && v <= 1.0; }
inline bool valid_basic(const MatchQualityThresholds &l) {
  return positive(l.overlap_distance_m) && ratio(l.min_overlap_ratio) &&
      positive(l.max_inlier_rmse_m) && positive(l.max_full_rmse_m) &&
      ratio(l.high_overlap_ratio) && l.high_overlap_ratio >= l.min_overlap_ratio &&
      positive(l.high_inlier_rmse_m) && l.high_inlier_rmse_m <= l.max_inlier_rmse_m &&
      positive(l.high_full_rmse_m) && l.high_full_rmse_m <= l.max_full_rmse_m;
}
inline bool valid_robust(const MatchQualityThresholds &l) {
  return positive(l.robust_distance_cap_m) &&
      l.robust_distance_cap_m >= l.overlap_distance_m &&
      std::isfinite(l.robust_distance_cap_m * l.robust_distance_cap_m) &&
      positive(l.max_robust_rmse_m) && l.max_robust_rmse_m <= l.robust_distance_cap_m &&
      positive(l.high_robust_rmse_m) && l.high_robust_rmse_m <= l.max_robust_rmse_m &&
      ratio(l.min_geometry_eigenvalue_ratio) && l.min_geometry_eigenvalue_ratio > 0.0 &&
      l.min_geometry_eigenvalue_ratio <= l.high_geometry_eigenvalue_ratio;
}
inline bool valid_ndt(const MatchQualityThresholds &l) {
  return positive(l.min_ndt_weight) && l.min_ndt_weight <= 1.0 &&
      ratio(l.min_ndt_support_ratio) && l.min_ndt_support_ratio > 0.0 &&
      ratio(l.high_ndt_support_ratio) && l.high_ndt_support_ratio >= l.min_ndt_support_ratio &&
      positive(l.geometry_rotation_scale_m) && ratio(l.high_geometry_eigenvalue_ratio) &&
      l.high_geometry_eigenvalue_ratio > 0.0;
}
inline Eigen::Matrix3d skew(const Eigen::Vector3d &p) {
  Eigen::Matrix3d s;
  s << 0, -p.z(), p.y(), p.z(), 0, -p.x(), -p.y(), p.x(), 0;
  return s;
}
}  // namespace relocalization_quality_detail

// A null NDT pointer retains nearest-neighbor-only evaluation for legacy
// mapping/loop-closure callers; that path cannot claim HIGH confidence.
// Online localization passes its actual NDT instance and requires support.
template<class PointT>
MatchQuality evaluate_match_quality(
    const pcl::PointCloud<PointT> &source,
    size_t target_point_count,
    const Eigen::Matrix4f &map_from_source,
    const pcl::search::KdTree<PointT> &target_tree,
    const MatchQualityThresholds &limits,
    QualityNdt<PointT> *ndt = nullptr)
{
  using namespace relocalization_quality_detail;
  MatchQuality out;
  out.source_points = source.size();
  const auto tree_cloud = target_tree.getInputCloud();
  if (source.empty() || source.size() < limits.min_source_points ||
      target_point_count == 0 || target_point_count < limits.min_target_points ||
      !tree_cloud || tree_cloud->size() != target_point_count) {
    out.reason = "insufficient_or_inconsistent_source_target";
    return out;
  }
  if (!map_from_source.allFinite() || !valid_basic(limits) ||
      (ndt && (!valid_ndt(limits) || !valid_robust(limits)))) {
    out.reason = "invalid_quality_config_or_nonfinite_transform";
    return out;
  }
  if (ndt && (!ndt->has_quality_target_cells() ||
              !positive(ndt->getResolution()) || !positive(ndt->quality_gauss_d2()))) {
    out.reason = "unusable_ndt_target_or_gaussian_model";
    return out;
  }

  pcl::PointCloud<PointT> transformed;
  pcl::transformPointCloud(source, transformed, map_from_source);
  pcl::Indices index(1);
  std::vector<float> squared_distance(1);
  double sum_squared = 0.0, inlier_squared = 0.0, robust_squared = 0.0;
  const double cap_sq = limits.robust_distance_cap_m * limits.robust_distance_cap_m;
  const double inlier_limit_sq = limits.overlap_distance_m * limits.overlap_distance_m;
  for (const auto &point : transformed) {
    if (!pcl::isFinite(point)) continue;
    if (target_tree.nearestKSearch(point, 1, index, squared_distance) <= 0 ||
        squared_distance.empty() || !std::isfinite(squared_distance.front()) ||
        squared_distance.front() < 0.0f) continue;
    ++out.matched_points;
    const double d2 = squared_distance.front();
    sum_squared += d2;
    if (ndt) robust_squared += std::min(d2, cap_sq);
    if (d2 <= inlier_limit_sq) {
      ++out.inlier_points;
      inlier_squared += d2;
    }
  }
  out.overlap_ratio = static_cast<double>(out.inlier_points) / out.source_points;
  if (out.matched_points == 0) {
    out.reason = "no_nearest_neighbors";
    return out;
  }
  out.fitness = sum_squared / static_cast<double>(out.matched_points);
  // Do not call a partial-match average a full-cloud RMSE. Invalid points or
  // failed NN queries invalidate the full-cloud acceptance gate.
  if (out.matched_points != out.source_points) {
    out.reason = "incomplete_nearest_neighbor_coverage";
    return out;
  }
  out.full_rmse = std::sqrt(out.fitness);
  if (ndt) {
    out.robust_mse = robust_squared / static_cast<double>(out.source_points);
    out.robust_rmse = std::sqrt(out.robust_mse);
  }
  if (out.inlier_points)
    out.inlier_rmse = std::sqrt(inlier_squared / static_cast<double>(out.inlier_points));
  if (!std::isfinite(out.fitness) || !std::isfinite(out.full_rmse) ||
      !std::isfinite(out.overlap_ratio)) {
    out.reason = "nonfinite_quality";
    return out;
  }
  const char *basic_reject = nullptr;
  if (out.overlap_ratio < limits.min_overlap_ratio) basic_reject = "overlap_below_min";
  else if (!std::isfinite(out.inlier_rmse) || out.inlier_rmse > limits.max_inlier_rmse_m)
    basic_reject = "inlier_rmse_above_max_or_invalid";
  else if (ndt && (!std::isfinite(out.robust_rmse) || !std::isfinite(out.robust_mse) ||
                   out.robust_rmse > limits.max_robust_rmse_m))
    basic_reject = "robust_rmse_above_max_or_invalid";
  else if (!ndt && out.full_rmse > limits.max_full_rmse_m)
    basic_reject = "full_rmse_above_legacy_max";
  if (basic_reject) {
    out.confidence = MatchConfidence::LOW;
    out.reason = basic_reject;
    return out;
  }
  if (!ndt) {
    out.confidence = MatchConfidence::ACCEPTABLE;
    out.reason = "basic_geometry_thresholds_passed_ndt_support_unavailable";
    return out;
  }

  // Reuse the final transformed cloud and the actual NDT grid. Radius lookup
  // follows PCL 1.12.1. Count points, not point-cell pairs, in the support ratio.
  using Grid = pcl::VoxelGridCovariance<PointT>;
  std::vector<typename Grid::LeafConstPtr> leaves;
  std::vector<float> voxel_distances;
  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  Matrix6 information = Matrix6::Zero();
  const Eigen::Vector3d origin = map_from_source.template block<3, 1>(0, 3).template cast<double>();
  const double d2_model = ndt->quality_gauss_d2();
  const auto &grid = ndt->quality_target_cells();
  for (const auto &point : transformed) {
    if (!pcl::isFinite(point)) continue;
    if (grid.radiusSearch(point, ndt->getResolution(), leaves, voxel_distances) <= 0) continue;
    const Eigen::Vector3d q(point.x, point.y, point.z);
    // Local perturbation at the sensor origin, map axes. Coordinates are
    // [delta_translation, L * delta_rotation], so all six have metre units.
    Eigen::Matrix<double, 3, 6> J;
    J.template leftCols<3>().setIdentity();
    J.template rightCols<3>() = -skew(q - origin) / limits.geometry_rotation_scale_m;
    bool raw_supported = false, effective_supported = false;
    double weight_sum = 0.0;
    Matrix6 point_information = Matrix6::Zero();
    for (const auto *leaf : leaves) {
      if (!leaf) continue;
      const Eigen::Matrix3d A = leaf->getInverseCov();
      const Eigen::Vector3d e = q - leaf->getMean();
      if (!A.allFinite() || !e.allFinite() || (A.diagonal().array() <= 0.0).any()) continue;
      const double m = e.dot(A * e);
      if (!std::isfinite(m) || m < -1e-9) continue;
      const double w = std::exp(-0.5 * d2_model * std::max(0.0, m));
      // Match the solver's validity check on the scaled exponential weight.
      if (!std::isfinite(w) || d2_model * w > 1.0) continue;
      raw_supported = true;
      if (w < limits.min_ndt_weight) continue;
      effective_supported = true;
      point_information.noalias() += w * J.transpose() * A * J;
      weight_sum += w;
    }
    if (raw_supported) ++out.voxel_supported_points;
    if (effective_supported) {
      ++out.effective_supported_points;
      // Limit the influence of points near multiple cells while retaining
      // absolute weight attenuation for weakly matching points.
      information += point_information / std::max(1.0, weight_sum);
    }
  }
  out.voxel_support_ratio = static_cast<double>(out.voxel_supported_points) / out.source_points;
  out.support_ratio = static_cast<double>(out.effective_supported_points) / out.source_points;
  out.support_available = true;
  if (out.support_ratio < limits.min_ndt_support_ratio) {
    out.confidence = MatchConfidence::LOW;
    out.reason = "insufficient_effective_ndt_support";
    return out;
  }
  // PSD Gauss-Newton-style proxy, not the original indefinite NDT Hessian.
  // Normalize by the entire source count. Covariance regularization may hide
  // weak directions; the spectrum is not a proof of global uniqueness.
  information /= static_cast<double>(out.source_points);
  information = (0.5 * (information + information.transpose())).eval();
  if (information.allFinite()) {
    Eigen::SelfAdjointEigenSolver<Matrix6> eig(information);
    if (eig.info() == Eigen::Success && eig.eigenvalues().allFinite()) {
      const double lo = eig.eigenvalues().minCoeff();
      const double hi = eig.eigenvalues().maxCoeff();
      if (hi > 0.0 && lo >= -1e-10 * hi) {
        out.geometry_min_eigenvalue = std::max(0.0, lo);
        out.geometry_max_eigenvalue = hi;
        out.geometry_condition = out.geometry_min_eigenvalue / hi;
        out.geometry_basis = eig.eigenvectors();
        out.geometry_eigenvalues = eig.eigenvalues().cwiseMax(0.);
        out.geometry_available = true;
      }
    }
  }
  // Robust distance must not turn an unobservable pose into an accepted one.
  if (!out.geometry_available || !std::isfinite(out.geometry_condition) ||
      out.geometry_condition < limits.min_geometry_eigenvalue_ratio) {
    out.confidence = MatchConfidence::LOW;
    out.reason = "insufficient_or_unavailable_geometry";
    return out;
  }
  out.confidence = MatchConfidence::ACCEPTABLE;
  out.reason = "robust_geometry_and_support_passed";
  if (out.geometry_available && out.support_ratio >= limits.high_ndt_support_ratio &&
      out.geometry_condition >= limits.high_geometry_eigenvalue_ratio &&
      out.overlap_ratio >= limits.high_overlap_ratio &&
      out.inlier_rmse <= limits.high_inlier_rmse_m && out.robust_rmse <= limits.high_robust_rmse_m) {
    out.confidence = MatchConfidence::HIGH;
    out.reason = "high_geometry_and_support_thresholds_passed";
  }
  return out;
}