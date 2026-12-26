#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

namespace fast_lio_geometry {
struct Result {
    bool valid = false;
    int weak_directions = 0;
    double ratio = 0.0;
};

// Scale angular coordinates into metres before comparing information.
// Downweight the corresponding LEFT singular modes of both H and residual.
// This is measurement-noise inflation, not a post-update pose projection.
// The implementation avoids constructing an N x N matrix.
inline Result downweight(Eigen::MatrixXd &h, Eigen::VectorXd &residual,
                         double rotation_scale, double min_ratio)
{
    Result result;
    if (h.cols() < 6 || h.rows() != residual.rows() || h.rows() == 0 ||
        !h.allFinite() || !residual.allFinite() ||
        !std::isfinite(rotation_scale) || rotation_scale <= 0 ||
        !std::isfinite(min_ratio) || min_ratio <= 0 || min_ratio > 1)
        return result;
    Eigen::MatrixXd j = h.leftCols<6>();
    j.rightCols<3>() /= rotation_scale;
    using Matrix6 = Eigen::Matrix<double, 6, 6>;
    const Matrix6 gram = j.transpose() * j;
    Eigen::SelfAdjointEigenSolver<Matrix6> eig(gram);
    if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite())
        return result;
    const double max_eigenvalue = eig.eigenvalues()(5);
    if (!(max_eigenvalue > 0) || eig.eigenvalues()(0) < -1e-10 * max_eigenvalue)
        return result;
    result.valid = true;
    result.ratio = std::max(0., eig.eigenvalues()(0)) / max_eigenvalue;
    for (int i = 0; i < 6; ++i) {
        const double value = std::max(0., eig.eigenvalues()(i));
        const double ratio = value / max_eigenvalue;
        if (ratio >= min_ratio) continue;
        ++result.weak_directions;
        if (ratio <= 1e-12) continue; // already numerically unobservable
        const Eigen::VectorXd u = j * eig.eigenvectors().col(i) / std::sqrt(value);
        const double scale = 1. - std::sqrt(ratio / min_ratio);
        const Eigen::RowVectorXd projected_h = u.transpose() * h;
        const double projected_residual = u.dot(residual);
        h.noalias() -= scale * u * projected_h;
        residual.noalias() -= scale * u * projected_residual;
    }
    return result;
}
}
