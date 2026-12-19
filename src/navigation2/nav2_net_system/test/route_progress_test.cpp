#include "route_progress.hpp"
#include <cmath>
#include <stdexcept>

using nav2_net_system::RouteProgress;
void check(bool condition)
{
  if (!condition) {throw std::runtime_error("route progress regression");}
}
int main()
{
  RouteProgress route;
  route.reset({{0, 0}, {1, 0}, {2, 0}, {2, 2}, {0, 2}});
  for (int i = 0; i < 100; ++i) {route.observe(0, 0);}
  check(route.progress() == 0.0);
  route.observe(0.5, 0);
  check(std::abs(route.progress() - 0.5) < 1e-9);
  check(route.confirmed() == 0.0);
  for (int i = 0; i < 100; ++i) {route.observe(0.5, 0);}
  check(std::abs(route.progress() - 0.5) < 1e-9);
  route.observe(0.1, 0);
  check(route.progress() >= 0.5 && route.progress() <= 0.5 + 1e-9);
  route.observe(0.1, 5);
  check(route.progress() <= 0.5 + 1e-9);
  route.confirm(2.0);
  check(route.progress() == 2.0 && route.confirmed() == 2.0);
  route.reset({{0, 0}, {1, 0}, {1, 1}, {0, 1}, {0, 0}});
  route.observe(0, 0);
  route.observe(0.04, 0);
  check(route.progress() <= 0.08 + 1e-9);
  route.reset({{0, 0}, {0, 0}, {1, 0}});
  route.observe(0, 0);
  route.observe(0.5, 0);
  check(std::abs(route.progress() - 0.5) < 1e-9);
  // Long routes and repeated XY poses (in-place turns) remain valid for
  // distance feedback. Progress must not drive any FollowPath slicing.
  route.reset({{0, 0}, {30, 0}, {30, 0}, {30, 0}, {60, 0}, {85, 0}});
  route.observe(0, 0);
  for (int i = 1; i <= 85; ++i) {
    route.observe(i, 0);
    check(std::abs(route.progress() - i) < 1e-9);
  }
  check(route.total() == 85.0);
  route.reset({{2, 2}, {2, 2}, {2, 2}, {2, 2}});
  for (int i = 0; i < 100; ++i) {route.observe(2, 2);}
  check(route.progress() == 0.0 && route.total() == 0.0);
  route.reset({});
  check(route.progress() == 0.0 && route.confirmed() == 0.0 && route.total() == 0.0);
}
