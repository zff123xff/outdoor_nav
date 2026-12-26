#include "geometry_correction.hpp"
#include <cassert>
int main() {
    auto prior = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d match = prior;
    match.translation() = Eigen::Vector3d(10., 10., 0.);
    Eigen::Matrix<double, 6, 1> eig = Eigen::Matrix<double, 6, 1>::Ones();
    eig(0) = .001;
    auto corrected = attenuate_geometry_correction(prior, match,
        Eigen::Matrix<double,6,6>::Identity(), eig, 5., .01);
    assert(std::abs(corrected.translation().x() - 1.) < 1e-10);
    assert(std::abs(corrected.translation().y() - 10.) < 1e-10);
}
