#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>
#include "nav2_input_bridge/gps_rebase.hpp"

int main()
{
  using namespace nav2_input_bridge;
  const GpsReference fcu{30.7939518, 120.8104288, 9.66429405266946};
  const GpsReference nav{30.8135548, 120.8344549, 9.0};
  const auto alignment = GpsRebase::between(fcu, nav);
  const auto target_in_fcu = project_gps(nav, fcu);
  const auto zero = alignment.apply(target_in_fcu);
  assert(std::hypot(zero.east, zero.north) < 1e-6);
  assert(std::abs(zero.up) < 1e-9);
  const auto actual = alignment.apply({2297.391357421875, 2182.172119140625, -0.72});
  assert(std::hypot(actual.east, actual.north) < 0.6);
  assert(std::abs(actual.up + 0.05570594733054) < 1e-6);
  const auto identity = GpsRebase::between(nav, nav).apply({1.0, 2.0, 3.0});
  assert(identity.east == 1.0 && identity.north == 2.0 && identity.up == 3.0);
  const auto shifted = alignment.apply({target_in_fcu.east + 10, target_in_fcu.north, target_in_fcu.up + 2});
  assert(std::abs(std::hypot(shifted.east, shifted.north) - 10.0) < 1e-8);
  assert(std::abs(shifted.up - 2.0) < 1e-9);
  const auto dateline = GpsRebase::between({0.0, 179.99, 4.0}, {0.0, -179.99, 5.0});
  assert(std::abs(dateline.translation.east + 2226.3898159) < 0.001);
  // Separations beyond the former 5 km gate are accepted. The reference
  // point itself must still align and the existing local transform is unchanged.
  const GpsReference far_nav{32.0, 120.0, 9.0};
  const auto far = GpsRebase::between(fcu, far_nav);
  assert(std::hypot(far.translation.east, far.translation.north) > 5000.0);
  const auto far_zero = far.apply(project_gps(far_nav, fcu));
  assert(std::hypot(far_zero.east, far_zero.north) < 1e-6);
  assert(std::abs(far_zero.up) < 1e-9);
  bool rejected = false;
  try {GpsRebase::between({NAN, 120.0, 9.0}, nav);}
  catch (const std::invalid_argument &) {rejected = true;}
  assert(rejected);
  std::cout << "rebased log: " << actual.east << ", " << actual.north << ", " << actual.up << '\n';
}
