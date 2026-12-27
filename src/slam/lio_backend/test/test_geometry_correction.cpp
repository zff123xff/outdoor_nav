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

    using Matrix = Eigen::Matrix<double, 6, 6>;
    const auto covariance = [&](const Matrix &axes, double residual, double support) {
        return ndt_anchor_covariance(axes, eig, 5., .01, residual, support);
    };
    const Matrix C = covariance(Matrix::Identity(), .2, 1.);
    assert(std::abs(C(0,0) - .4) < 1e-12);
    assert(std::abs(C(1,1) - .04) < 1e-12);
    assert(std::abs(C(3,3) - .04/25) < 1e-12);
    assert(covariance(Matrix::Identity(), .4, .5).isApprox(8*C));
    Matrix axes = Matrix::Identity();
    axes.col(1).swap(axes.col(0));
    assert(std::abs(covariance(axes, .2, 1.)(1,1) - .4) < 1e-12);
    axes = Matrix::Identity();
    axes(0,0) = axes(4,4) = axes(4,0) = std::sqrt(.5);
    axes(0,4) = -axes(4,0);
    const Matrix mixed = covariance(axes, .2, 1.);
    assert(std::abs(mixed(0,4) - .18/5) < 1e-12);
    assert(mixed.isApprox(mixed.transpose()));
    assert(covariance(axes, 0., 1.).diagonal().minCoeff() > 0.);
}
