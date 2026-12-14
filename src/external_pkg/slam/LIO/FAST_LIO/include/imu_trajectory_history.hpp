#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

// A bounded, time ordered trajectory used to interpolate scan-time states.
// It is deliberately separate from the ESIKF integration and update logic.
class ImuTrajectoryHistory {
public:
  enum class IntervalQuality { kNormal, kTolerableImuGap };

  struct Node {
    int64_t time_ns = 0;
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d acceleration_world = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_velocity_body = Eigen::Vector3d::Zero();
    // Quality of the trajectory interval ending at this node.
    IntervalQuality interval_quality = IntervalQuality::kNormal;
  };
  using NodeDeque = std::deque<Node, Eigen::aligned_allocator<Node>>;

  enum class QueryFailure {
    kNone, kInsufficientNodes, kBeforeWindow, kAfterHistory,
    kInterpolationGap, kInvalidBracket, kNonFiniteResult
  };

  // The default 80 ms gap limit matches MID360's sample-gap guard.
  void set_limits(double seconds, size_t max_nodes,
                  double max_interpolation_interval_seconds = 0.08) {
    const int64_t duration = checked_ns(seconds, "history duration");
    const int64_t max_interval = checked_ns(max_interpolation_interval_seconds,
                                            "maximum interpolation interval");
    if (max_nodes < 2) throw std::invalid_argument("history max_nodes must be at least 2");
    duration_ns_ = duration;
    max_interpolation_interval_ns_ = max_interval;
    max_nodes_ = max_nodes;
    prune();
  }

  bool append(Node node) {
    if (!normalize_and_validate(node)) return false;
    if (!nodes_.empty() && node.time_ns < nodes_.back().time_ns) return false;
    if (!nodes_.empty() && node.time_ns == nodes_.back().time_ns) nodes_.back() = node;
    else nodes_.push_back(node);
    prune();
    return true;
  }

  // Stage the complete batch, including duplicate-time replacement and pruning,
  // before swapping it into the live cache.
  bool append_batch(const NodeDeque &batch) {
    NodeDeque staged = nodes_;
    for (Node node : batch) {
      if (!normalize_and_validate(node)) return false;
      if (!staged.empty() && node.time_ns < staged.back().time_ns) return false;
      if (!staged.empty() && node.time_ns == staged.back().time_ns) staged.back() = node;
      else staged.push_back(node);
      prune(staged);
    }
    nodes_.swap(staged);
    return true;
  }

  bool query(int64_t time_ns, Node &out, QueryFailure *failure = nullptr) const {
    auto fail = [&](QueryFailure why) { if (failure) *failure = why; return false; };
    if (nodes_.size() < 2) return fail(QueryFailure::kInsufficientNodes);
    const int64_t start = std::max(cutoff_ns(nodes_.back().time_ns), nodes_.front().time_ns);
    if (time_ns < start) return fail(QueryFailure::kBeforeWindow);
    if (time_ns > nodes_.back().time_ns) return fail(QueryFailure::kAfterHistory);

    auto right = std::lower_bound(nodes_.begin(), nodes_.end(), time_ns,
      [](const Node &node, int64_t t) { return node.time_ns < t; });
    if (right == nodes_.end()) return fail(QueryFailure::kAfterHistory);
    if (right->time_ns == time_ns) { out = *right; if (failure) *failure = QueryFailure::kNone; return true; }
    if (right == nodes_.begin()) return fail(QueryFailure::kBeforeWindow);
    const Node &b = *right, &a = *std::prev(right);
    const long double span_ns = static_cast<long double>(b.time_ns) - a.time_ns;
    if (!(span_ns > 0.0L)) return fail(QueryFailure::kInvalidBracket);
    if (span_ns > static_cast<long double>(max_interpolation_interval_ns_))
      return fail(QueryFailure::kInterpolationGap);

    const double dt = static_cast<double>(span_ns * 1e-9L);
    const double u = static_cast<double>((static_cast<long double>(time_ns) - a.time_ns) / span_ns);
    const double u2 = u * u, u3 = u2 * u;
    const double h00 = 2*u3 - 3*u2 + 1, h10 = u3 - 2*u2 + u;
    const double h01 = -2*u3 + 3*u2, h11 = u3 - u2;
    out.time_ns = time_ns;
    out.position = h00*a.position + (h10*dt)*a.velocity + h01*b.position + (h11*dt)*b.velocity;
    // Analytic first derivative of the Hermite position polynomial.
    out.velocity = ((6*u2-6*u)*a.position + (3*u2-4*u+1)*dt*a.velocity +
                    (-6*u2+6*u)*b.position + (3*u2-2*u)*dt*b.velocity) / dt;
    // Hermite second derivative; endpoint acceleration fields are not constraints.
    out.acceleration_world = ((12*u-6)*a.position + (-12*u+6)*b.position)/(dt*dt) +
      ((6*u-4)*a.velocity + (6*u-2)*b.velocity)/dt;
    out.rotation = a.rotation.slerp(u, b.rotation).normalized();
    out.angular_velocity_body = (1-u)*a.angular_velocity_body + u*b.angular_velocity_body;
    if (!finite(out.position) || !finite(out.velocity) || !finite(out.acceleration_world) ||
        !finite(out.angular_velocity_body) || !finite_quaternion(out.rotation))
      return fail(QueryFailure::kNonFiniteResult);
    if (failure) *failure = QueryFailure::kNone;
    return true;
  }

  // Report whether every trajectory segment needed to transform a sample at
  // from_ns to the reference pose at to_ns was produced from normal IMU
  // cadence.  The quality belongs to the interval (node[i-1], node[i]].
  bool interval_is_reliable(int64_t from_ns, int64_t to_ns,
                            bool &contains_tolerable_gap) const {
    contains_tolerable_gap = false;
    if (from_ns > to_ns) return false;
    Node from, to;
    if (!query(from_ns, from) || !query(to_ns, to)) return false;
    if (from_ns == to_ns) return true;
    for (size_t i = 1; i < nodes_.size(); ++i) {
      if (nodes_[i].time_ns <= from_ns || nodes_[i - 1].time_ns >= to_ns) continue;
      if (nodes_[i].interval_quality == IntervalQuality::kTolerableImuGap)
        contains_tolerable_gap = true;
    }
    return true;
  }

  // Apply a world-frame rigid correction and a smooth endpoint velocity
  // correction. The rigid transform does not reconstruct historical ESIKF
  // bias, gravity, or velocity updates; it is only a bounded trajectory alignment.
  bool align_endpoint(const Eigen::Quaterniond &posterior_rotation,
                     const Eigen::Vector3d &posterior_position,
                     const Eigen::Vector3d &posterior_velocity,
                     double max_translation_m = 1.0,
                     double max_angle_rad = 0.5,
                     double max_velocity_correction_mps = 2.0) {
    if (nodes_.empty() || !finite_quaternion(posterior_rotation) || !finite(posterior_position) ||
        !finite(posterior_velocity) || !std::isfinite(max_translation_m) || max_translation_m < 0 ||
        !std::isfinite(max_angle_rad) || max_angle_rad < 0 ||
        !std::isfinite(max_velocity_correction_mps) || max_velocity_correction_mps < 0) return false;
    const Node &last = nodes_.back();
    const Eigen::Quaterniond target_q = posterior_rotation.normalized();
    const Eigen::Quaterniond delta_q = (target_q * last.rotation.conjugate()).normalized();
    const Eigen::Vector3d translation = posterior_position - delta_q * last.position;
    const Eigen::Vector3d delta_v = posterior_velocity - delta_q * last.velocity;
    if (!finite(translation) || !finite(delta_v) || translation.norm() > max_translation_m ||
        delta_q.angularDistance(Eigen::Quaterniond::Identity()) > max_angle_rad ||
        delta_v.norm() > max_velocity_correction_mps) return false;

    const long double duration_ns = static_cast<long double>(last.time_ns) - nodes_.front().time_ns;
    const double duration = static_cast<double>(duration_ns * 1e-9L);
    if (nodes_.size() > 1 && (!(duration > 0.0) || !std::isfinite(duration))) return false;
    // max |h(u)| = 16/81 for h=-4u^3+7u^4-3u^5.
    if (nodes_.size() > 1 && (16.0/81.0)*duration*delta_v.norm() > max_translation_m) return false;

    NodeDeque staged = nodes_;
    for (Node &node : staged) {
      node.position = delta_q * node.position + translation;
      node.rotation = (delta_q * node.rotation).normalized();
      node.velocity = delta_q * node.velocity;
      node.acceleration_world = delta_q * node.acceleration_world;
      if (nodes_.size() > 1) {
        const double u = static_cast<double>((static_cast<long double>(node.time_ns)-nodes_.front().time_ns)/duration_ns);
        const double u2=u*u, u3=u2*u, u4=u3*u, u5=u4*u;
        const double h=-4*u3+7*u4-3*u5;
        const double dh=-12*u2+28*u3-15*u4;
        const double ddh=-24*u+84*u2-60*u3;
        node.position += (h*duration)*delta_v;
        node.velocity += dh*delta_v;
        node.acceleration_world += (ddh/duration)*delta_v;
      } else node.velocity += delta_v;
      if (!finite(node.position) || !finite(node.velocity) || !finite(node.acceleration_world) ||
          !finite_quaternion(node.rotation)) return false;
    }
    Node &end = staged.back();
    if ((end.position-posterior_position).norm() > 1e-9 ||
        end.rotation.angularDistance(target_q) > 1e-9 ||
        (end.velocity-posterior_velocity).norm() > 1e-9) return false;
    nodes_.swap(staged);
    return true;
  }

  void clear() { nodes_.clear(); }
  size_t size() const { return nodes_.size(); }
  size_t max_nodes() const { return max_nodes_; }
  int64_t begin_ns() const { return nodes_.empty() ? 0 : nodes_.front().time_ns; }
  int64_t end_ns() const { return nodes_.empty() ? 0 : nodes_.back().time_ns; }
  bool query_begin_ns(int64_t &out) const {
    if (nodes_.size() < 2) return false;
    out = std::max(cutoff_ns(nodes_.back().time_ns), nodes_.front().time_ns);
    return out <= nodes_.back().time_ns;
  }
  const NodeDeque &nodes() const { return nodes_; }

private:
  static bool finite(const Eigen::Vector3d &v) { return v.array().isFinite().all(); }
  static bool finite_quaternion(const Eigen::Quaterniond &q) {
    return std::isfinite(q.w()) && std::isfinite(q.x()) && std::isfinite(q.y()) && std::isfinite(q.z()) &&
           q.squaredNorm() > 1e-24;
  }
  static bool normalize_and_validate(Node &node) {
    if (!finite_quaternion(node.rotation) || !finite(node.position) || !finite(node.velocity) ||
        !finite(node.acceleration_world) || !finite(node.angular_velocity_body)) return false;
    node.rotation.normalize();
    return true;
  }
  static int64_t checked_ns(double seconds, const char *name) {
    if (!std::isfinite(seconds) || seconds <= 0.0)
      throw std::invalid_argument(std::string(name) + " must be finite and positive");
    const long double ns = static_cast<long double>(seconds) * 1000000000.0L;
    if (ns < 1.0L || ns > static_cast<long double>(std::numeric_limits<int64_t>::max()))
      throw std::invalid_argument(std::string(name) + " is outside int64 nanosecond range");
    return static_cast<int64_t>(ns);
  }
  int64_t cutoff_ns(int64_t end) const {
    if (duration_ns_ <= 0) return std::numeric_limits<int64_t>::min();
    if (end < std::numeric_limits<int64_t>::min() + duration_ns_)
      return std::numeric_limits<int64_t>::min();
    return end - duration_ns_;
  }
  void prune(NodeDeque &nodes) const {
    if (!nodes.empty()) {
      const int64_t cutoff = cutoff_ns(nodes.back().time_ns);
      while (nodes.size() > 2 && nodes[1].time_ns < cutoff) nodes.pop_front();
    }
    while (nodes.size() > max_nodes_) nodes.pop_front();
  }
  void prune() { prune(nodes_); }

  NodeDeque nodes_;
  int64_t duration_ns_ = 500000000;
  int64_t max_interpolation_interval_ns_ = 80000000;
  size_t max_nodes_ = 4096;
};
