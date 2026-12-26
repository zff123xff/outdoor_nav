#include "geometry_observability.hpp"
#include <cassert>
int main() {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(6, 12);
    H.leftCols<6>().setIdentity();
    H(0,0) = 0.01;
    Eigen::VectorXd r = Eigen::VectorXd::Ones(6);
    auto result = fast_lio_geometry::downweight(H, r, 1., .01);
    assert(result.valid && result.weak_directions == 1);
    assert(std::abs(H(0,0) - .001) < 1e-10);
    assert(std::abs(r(0) - .1) < 1e-10 && std::abs(r(1)-1.) < 1e-10);
    H.setZero();
    assert(!fast_lio_geometry::downweight(H, r, 1., .01).valid);
}
