#include "core_ai/sensor_fusion/navigation_ekf.hpp"

#include <cmath>
#include <limits>

namespace CoreAI {
namespace {

constexpr std::size_t dimension = NavigationEkf::state_dimension;

bool finite(double value) {
    return std::isfinite(value);
}

bool finite_vector(const Vector3D& value) {
    return finite(value.x) && finite(value.y) && finite(value.z);
}

std::array<double, 3> components(const Vector3D& value) {
    return {value.x, value.y, value.z};
}

double& at(std::array<double, dimension * dimension>& matrix,
           std::size_t row, std::size_t column) {
    return matrix[row * dimension + column];
}

double at(const std::array<double, dimension * dimension>& matrix,
          std::size_t row, std::size_t column) {
    return matrix[row * dimension + column];
}

} // namespace

bool NavigationEkf::initialize(const NavigationEstimate& initial,
                               const Vector3D& position_variance,
                               const Vector3D& velocity_variance) {
    if (!finite_vector(initial.position_ned_m) || !finite_vector(initial.velocity_ned_m_s) ||
        !finite_vector(position_variance) || !finite_vector(velocity_variance)) {
        return false;
    }
    const auto position_var = components(position_variance);
    const auto velocity_var = components(velocity_variance);
    std::array<double, dimension * dimension> covariance{};
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
        if (position_var[axis] < 0.0 || velocity_var[axis] < 0.0) return false;
        at(covariance, axis, axis) = position_var[axis];
        at(covariance, axis + 3U, axis + 3U) = velocity_var[axis];
    }
    estimate_ = initial;
    covariance_ = covariance;
    initialized_ = true;
    return true;
}

bool NavigationEkf::predict(const Vector3D& acceleration, double dt,
                            double process_noise) {
    if (!initialized_ || !finite_vector(acceleration) || !finite(dt) || dt <= 0.0 ||
        dt > 1.0 || !finite(process_noise) || process_noise < 0.0) {
        return false;
    }

    const auto position = components(estimate_.position_ned_m);
    const auto velocity = components(estimate_.velocity_ned_m_s);
    const auto accel = components(acceleration);
    std::array<double, dimension> next_state{};
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
        next_state[axis] = position[axis] + velocity[axis] * dt +
                           0.5 * accel[axis] * dt * dt;
        next_state[axis + 3U] = velocity[axis] + accel[axis] * dt;
    }

    std::array<double, dimension * dimension> transition{};
    for (std::size_t i = 0U; i < dimension; ++i) at(transition, i, i) = 1.0;
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
        at(transition, axis, axis + 3U) = dt;
    }
    std::array<double, dimension * dimension> fp{};
    std::array<double, dimension * dimension> next_covariance{};
    for (std::size_t row = 0U; row < dimension; ++row) {
        for (std::size_t column = 0U; column < dimension; ++column) {
            for (std::size_t inner = 0U; inner < dimension; ++inner) {
                at(fp, row, column) += at(transition, row, inner) *
                                       at(covariance_, inner, column);
            }
        }
    }
    for (std::size_t row = 0U; row < dimension; ++row) {
        for (std::size_t column = 0U; column < dimension; ++column) {
            for (std::size_t inner = 0U; inner < dimension; ++inner) {
                at(next_covariance, row, column) += at(fp, row, inner) *
                                                    at(transition, column, inner);
            }
        }
    }
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
        at(next_covariance, axis, axis) += process_noise * dt4 * 0.25;
        at(next_covariance, axis, axis + 3U) += process_noise * dt3 * 0.5;
        at(next_covariance, axis + 3U, axis) += process_noise * dt3 * 0.5;
        at(next_covariance, axis + 3U, axis + 3U) += process_noise * dt2;
    }
    for (const double value : next_state) {
        if (!finite(value)) return false;
    }
    for (std::size_t i = 0U; i < dimension; ++i) {
        if (!finite(at(next_covariance, i, i)) || at(next_covariance, i, i) < 0.0) {
            return false;
        }
    }
    estimate_ = {
        {next_state[0], next_state[1], next_state[2]},
        {next_state[3], next_state[4], next_state[5]}
    };
    covariance_ = next_covariance;
    return true;
}

bool NavigationEkf::update_scalar(std::size_t state_index, double measurement,
                                 double measurement_variance) {
    if (!initialized_ || state_index >= dimension || !finite(measurement) ||
        !finite(measurement_variance) || measurement_variance <= 0.0) {
        return false;
    }

    std::array<double, dimension> state{
        estimate_.position_ned_m.x, estimate_.position_ned_m.y,
        estimate_.position_ned_m.z, estimate_.velocity_ned_m_s.x,
        estimate_.velocity_ned_m_s.y, estimate_.velocity_ned_m_s.z
    };
    const double innovation_variance = at(covariance_, state_index, state_index) +
                                       measurement_variance;
    if (!finite(innovation_variance) || innovation_variance <= 0.0) return false;
    const double innovation = measurement - state[state_index];
    std::array<double, dimension> gain{};
    for (std::size_t row = 0U; row < dimension; ++row) {
        gain[row] = at(covariance_, row, state_index) / innovation_variance;
        state[row] += gain[row] * innovation;
        if (!finite(state[row])) return false;
    }

    std::array<double, dimension * dimension> residual_transform{};
    for (std::size_t row = 0U; row < dimension; ++row) {
        for (std::size_t column = 0U; column < dimension; ++column) {
            at(residual_transform, row, column) =
                (row == column ? 1.0 : 0.0) -
                (column == state_index ? gain[row] : 0.0);
        }
    }
    std::array<double, dimension * dimension> transformed_covariance{};
    std::array<double, dimension * dimension> next_covariance{};
    for (std::size_t row = 0U; row < dimension; ++row) {
        for (std::size_t column = 0U; column < dimension; ++column) {
            for (std::size_t inner = 0U; inner < dimension; ++inner) {
                at(transformed_covariance, row, column) +=
                    at(residual_transform, row, inner) *
                    at(covariance_, inner, column);
            }
        }
    }
    for (std::size_t row = 0U; row < dimension; ++row) {
        for (std::size_t column = 0U; column < dimension; ++column) {
            for (std::size_t inner = 0U; inner < dimension; ++inner) {
                at(next_covariance, row, column) +=
                    at(transformed_covariance, row, inner) *
                    at(residual_transform, column, inner);
            }
            at(next_covariance, row, column) +=
                gain[row] * measurement_variance * gain[column];
        }
    }
    for (std::size_t row = 0U; row < dimension; ++row) {
        for (std::size_t column = row; column < dimension; ++column) {
            const double symmetric =
                0.5 * (at(next_covariance, row, column) +
                       at(next_covariance, column, row));
            if (!finite(symmetric)) return false;
            at(next_covariance, row, column) = symmetric;
            at(next_covariance, column, row) = symmetric;
        }
        if (at(next_covariance, row, row) < 0.0) return false;
    }

    estimate_ = {{state[0], state[1], state[2]}, {state[3], state[4], state[5]}};
    covariance_ = next_covariance;
    return true;
}

bool NavigationEkf::update_gnss_position(const Vector3D& position,
                                         const Vector3D& variance) {
    if (!finite_vector(position) || !finite_vector(variance) ||
        variance.x <= 0.0 || variance.y <= 0.0 || variance.z <= 0.0) {
        return false;
    }
    const auto previous_estimate = estimate_;
    const auto previous_covariance = covariance_;
    if (update_scalar(0U, position.x, variance.x) &&
        update_scalar(1U, position.y, variance.y) &&
        update_scalar(2U, position.z, variance.z)) {
        return true;
    }
    estimate_ = previous_estimate;
    covariance_ = previous_covariance;
    return false;
}

bool NavigationEkf::update_barometric_altitude(double altitude_msl,
                                               double variance) {
    if (!finite(altitude_msl)) return false;
    return update_scalar(2U, -altitude_msl, variance);
}

bool NavigationEkf::update_terrain_aided_altitude(double terrain_elevation,
                                                  double height_above_terrain,
                                                  double variance) {
    if (!finite(terrain_elevation) || !finite(height_above_terrain) ||
        height_above_terrain < 0.0) {
        return false;
    }
    return update_barometric_altitude(terrain_elevation + height_above_terrain,
                                      variance);
}

double NavigationEkf::covariance(std::size_t row, std::size_t column) const {
    if (row >= dimension || column >= dimension) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return at(covariance_, row, column);
}

} // namespace CoreAI
