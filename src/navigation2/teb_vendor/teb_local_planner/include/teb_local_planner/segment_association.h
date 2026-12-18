// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace teb_local_planner::segment_association
{
// Ordinary near cells compete within eight robot-relative bearing sectors.
// Contact and previously blocking cells never compete or count toward this cap.
constexpr std::size_t sectors=8;
constexpr double contact_epsilon=1e-9;
struct Candidate
{
  std::size_t index;
  double alpha, distance, bearing;
  bool feedback;
};
// Only discount the portion already covered by unary edges. Restore full
// information when the interior is closer by a sampling step, or in contact.
inline double overlapScale(const Candidate & sample, double left, double right,
                           double step, double minimum_scale)
{
  if (sample.feedback || sample.distance <= contact_epsilon || !(step > 0.)) return 1.;
  const auto coverage = [&](double endpoint_distance) {
    if (!std::isfinite(endpoint_distance)) return 0.;
    return std::clamp(1. - (endpoint_distance - sample.distance) / step, 0., 1.);
  };
  const double overlap = (1. - sample.alpha) * coverage(left) + sample.alpha * coverage(right);
  const double fade = std::min(1., sample.distance / step);
  return 1. - (1. - minimum_scale) * overlap * fade;
}

inline std::size_t sector(double bearing)
{
  constexpr double pi=3.14159265358979323846;
  const double width=2.*pi/sectors;
  double a=std::fmod(bearing+0.5*width,2.*pi);
  if (a<0.) a+=2.*pi;
  return std::min(sectors-1,static_cast<std::size_t>(a/width));
}
class Selection
{
public:
  void add(Candidate c)
  {
    ++relevant_;
    if (c.distance<=contact_epsilon) {
      ++contacts_;
      protected_.push_back(c);
    } else if (c.feedback) {
      ++feedback_;
      protected_.push_back(c);
    } else {
      auto &best=ordinary_[sector(c.bearing)];
      if (!best || c.distance<best->distance ||
          (c.distance==best->distance && c.index<best->index)) best=c;
    }
  }
  std::vector<Candidate> selected() const
  {
    auto result=protected_;
    for (const auto &c:ordinary_) if (c) result.push_back(*c);
    std::sort(result.begin(),result.end(),[](const Candidate &a,const Candidate &b){
      return a.index<b.index;
    });
    return result;
  }
  std::size_t relevant() const {return relevant_;}
  std::size_t contacts() const {return contacts_;}
  std::size_t feedbackOnly() const {return feedback_;}
private:
  std::array<std::optional<Candidate>,sectors> ordinary_{};
  std::vector<Candidate> protected_;
  std::size_t relevant_{0},contacts_{0},feedback_{0};
};
}  // namespace teb_local_planner::segment_association
