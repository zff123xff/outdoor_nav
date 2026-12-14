#include "fast_lio_state_validation.hpp"

#include <limits>
#include <stdexcept>

int main()
{
    state_ikfom valid;
    valid.pos.setZero();
    valid.rot.setIdentity();
    valid.offset_R_L_I.setIdentity();
    valid.offset_T_L_I.setZero();
    valid.vel.setZero();
    valid.bg.setZero();
    valid.ba.setZero();
    std::string bad;
    if (!fast_lio_state_finite(valid, &bad)) throw std::runtime_error("finite state rejected: " + bad);

    auto invalid = valid;
    invalid.pos[1] = std::numeric_limits<double>::quiet_NaN();
    if (fast_lio_state_finite(invalid, &bad) || bad != "pos[1]")
        throw std::runtime_error("state component diagnosis failed: " + bad);

    Eigen::Matrix<double, 23, 23> covariance = Eigen::Matrix<double, 23, 23>::Identity();
    if (!fast_lio_covariance_finite(covariance, &bad)) throw std::runtime_error("finite covariance rejected");
    covariance(4, 7) = std::numeric_limits<double>::infinity();
    if (fast_lio_covariance_finite(covariance, &bad) || bad != "[4][7]")
        throw std::runtime_error("covariance location diagnosis failed: " + bad);

    using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;
    Filter filter;
    auto predicted_state = valid;
    predicted_state.pos[0] = 3.25;
    Eigen::Matrix<double, 23, 23> predicted_covariance =
        2.0 * Eigen::Matrix<double, 23, 23>::Identity();
    filter.change_x(predicted_state);
    filter.change_P(predicted_covariance);
    auto contaminated_state = predicted_state;
    contaminated_state.pos[0] = std::numeric_limits<double>::quiet_NaN();
    auto contaminated_covariance = predicted_covariance;
    contaminated_covariance(2, 9) = std::numeric_limits<double>::infinity();
    filter.change_x(contaminated_state);
    filter.change_P(contaminated_covariance);

    restore_fast_lio_prediction(filter, predicted_state, predicted_covariance);
    if (!fast_lio_state_finite(filter.get_x()) || !fast_lio_covariance_finite(filter.get_P()) ||
        std::abs(filter.get_x().pos[0] - 3.25) > 1e-12 ||
        (filter.get_P() - predicted_covariance).norm() != 0.0)
        throw std::runtime_error("prediction snapshot restoration failed");
}
