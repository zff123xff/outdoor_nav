#pragma once

#include <cmath>
#include <string>

#include <Eigen/Core>
#include "use-ikfom.hpp"

inline bool fast_lio_state_finite(const state_ikfom &state, std::string *bad_component = nullptr)
{
    const auto check_vector = [bad_component](const auto &value, const char *name) {
        for (int i = 0; i < value.size(); ++i) {
            if (!std::isfinite(value[i])) {
                if (bad_component) *bad_component = std::string(name) + "[" + std::to_string(i) + "]";
                return false;
            }
        }
        return true;
    };
    if (!check_vector(state.pos, "pos") || !check_vector(state.rot.coeffs(), "rot.coeffs") ||
        !check_vector(state.offset_R_L_I.coeffs(), "offset_R_L_I.coeffs") ||
        !check_vector(state.offset_T_L_I, "offset_T_L_I") || !check_vector(state.vel, "vel") ||
        !check_vector(state.bg, "bg") || !check_vector(state.ba, "ba")) return false;
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(state.grav[axis])) {
            if (bad_component) *bad_component = "grav[" + std::to_string(axis) + "]";
            return false;
        }
    }
    return true;
}

template<typename Derived>
bool fast_lio_covariance_finite(const Eigen::MatrixBase<Derived> &covariance,
                                std::string *bad_location = nullptr)
{
    for (Eigen::Index row = 0; row < covariance.rows(); ++row) {
        for (Eigen::Index col = 0; col < covariance.cols(); ++col) {
            if (!std::isfinite(covariance(row, col))) {
                if (bad_location)
                    *bad_location = "[" + std::to_string(row) + "][" + std::to_string(col) + "]";
                return false;
            }
        }
    }
    return true;
}


template<typename Filter, typename State, typename Covariance>
void restore_fast_lio_prediction(Filter &filter, const State &state, const Covariance &covariance)
{
    auto mutable_state = state;
    filter.change_x(mutable_state);
    auto mutable_covariance = covariance;
    filter.change_P(mutable_covariance);
}
