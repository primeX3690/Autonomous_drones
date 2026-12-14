#include "core_ai/sensor_fusion/navigation_ekf.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace CoreAI {
namespace {

constexpr std::size_t dimension = NavigationEkf::state_dimension;
constexpr double gravity_m_s2 = 9.80665;

bool finite(double value) {
    return std::isfinite(value);
}

bool finite_vector(const Vector3D& value) {
    return finite(value.x) && finite(value.y) && finite(value.z);
}

bool finite_quaternion(const Quaternion& q) {
    return finite(q.w) && finite(q.x) && finite(q.y) && finite(q.z);
}

double vector_norm(const Vector3D& v) {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

Quaternion normalize_quat(const Quaternion& q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!finite(n) || n <= 1e-12) return {1.0, 0.0, 0.0, 0.0};
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

Quaternion conjugate_quat(const Quaternion& q) {
    return {q.w, -q.x, -q.y, -q.z};
}

Vector3D rotate_vec(const Quaternion& q_in, const Vector3D& v) {
    const Quaternion q = normalize_quat(q_in);
    const double ux = q.x;
    const double uy = q.y;
    const double uz = q.z;
    const double cx = uy * v.z - uz * v.y;
    const double cy = uz * v.x - ux * v.z;
    const double cz = ux * v.y - uy * v.x;
    const double ccx = uy * cz - uz * cy;
    const double ccy = uz * cx - ux * cz;
    const double ccz = ux * cy - uy * cx;
    return {
        v.x + 2.0 * (q.w * cx + ccx),
        v.y + 2.0 * (q.w * cy + ccy),
        v.z + 2.0 * (q.w * cz + ccz)
    };
}

double wrap_pi(double radians) {
    const double two_pi = 2.0 * std::acos(-1.0);
    return std::remainder(radians, two_pi);
}

double quat_yaw_rad(const Quaternion& q) {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

Quaternion propagate_quat(const Quaternion& q_in, const Vector3D& gyro_rad_s, double dt) {
    const Quaternion q = normalize_quat(q_in);
    const double wx = gyro_rad_s.x;
    const double wy = gyro_rad_s.y;
    const double wz = gyro_rad_s.z;
    const Quaternion qdot{
        -0.5 * (q.x * wx + q.y * wy + q.z * wz),
         0.5 * (q.w * wx + q.y * wz - q.z * wy),
         0.5 * (q.w * wy + q.z * wx - q.x * wz),
         0.5 * (q.w * wz + q.x * wy - q.y * wx)
    };
    return normalize_quat({
        q.w + qdot.w * dt,
        q.x + qdot.x * dt,
        q.y + qdot.y * dt,
        q.z + qdot.z * dt
    });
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

// Computes y^T * S^{-1} * y for a 3x3 symmetric positive-definite innovation matrix S.
bool mahalanobis_3x3(const std::array<std::array<double, 3>, 3>& s,
                     const std::array<double, 3>& y,
                     double& dist_sq) {
    const double c00 = s[1][1] * s[2][2] - s[1][2] * s[2][1];
    const double c01 = -(s[1][0] * s[2][2] - s[1][2] * s[2][0]);
    const double c02 = s[1][0] * s[2][1] - s[1][1] * s[2][0];
    const double det = s[0][0] * c00 + s[0][1] * c01 + s[0][2] * c02;
    if (!finite(det) || det <= 1e-18) return false;

    const double c11 = s[0][0] * s[2][2] - s[0][2] * s[2][0];
    const double c12 = -(s[0][0] * s[2][1] - s[0][1] * s[2][0]);
    const double c22 = s[0][0] * s[1][1] - s[0][1] * s[1][0];

    const double inv_y0 = (c00 * y[0] + c01 * y[1] + c02 * y[2]) / det;
    const double inv_y1 = (c01 * y[0] + c11 * y[1] + c12 * y[2]) / det;
    const double inv_y2 = (c02 * y[0] + c12 * y[1] + c22 * y[2]) / det;

    dist_sq = y[0] * inv_y0 + y[1] * inv_y1 + y[2] * inv_y2;
    return finite(dist_sq) && dist_sq >= 0.0;
}

bool mahalanobis_2x2(double s00, double s01, double s11,
                     double y0, double y1, double& dist_sq) {
    const double det = s00 * s11 - s01 * s01;
    if (!finite(det) || det <= 1e-18) return false;
    const double inv0 = (s11 * y0 - s01 * y1) / det;
    const double inv1 = (-s01 * y0 + s00 * y1) / det;
    dist_sq = y0 * inv0 + y1 * inv1;
    return finite(dist_sq) && dist_sq >= 0.0;
}

} // namespace

bool NavigationEkf::initialize(const NavigationEstimate& initial,
                               const Vector3D& position_variance,
                               const Vector3D& velocity_variance) {
    if (!finite_vector(initial.position_ned_m) || !finite_vector(initial.velocity_ned_m_s) ||
        !finite_quaternion(initial.attitude_body_to_ned) ||
        !finite_vector(position_variance) || !finite_vector(velocity_variance)) {
        return false;
    }
    const double qn = initial.attitude_body_to_ned.w * initial.attitude_body_to_ned.w +
                      initial.attitude_body_to_ned.x * initial.attitude_body_to_ned.x +
                      initial.attitude_body_to_ned.y * initial.attitude_body_to_ned.y +
                      initial.attitude_body_to_ned.z * initial.attitude_body_to_ned.z;
    if (qn < 1e-12) return false;

    const auto position_var = components(position_variance);
    const auto velocity_var = components(velocity_variance);
    std::array<double, dimension * dimension> covariance{};
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
        if (position_var[axis] < 0.0 || velocity_var[axis] < 0.0) return false;
        at(covariance, axis, axis) = position_var[axis];
        at(covariance, axis + 3U, axis + 3U) = velocity_var[axis];
    }
    estimate_ = initial;
    estimate_.attitude_body_to_ned = normalize_quat(initial.attitude_body_to_ned);
    covariance_ = covariance;
    diagnostics_ = NavigationDiagnostics{};
    last_nominal_accel_body_ = {0.0, 0.0, -gravity_m_s2};
    last_nominal_gyro_body_ = {0.0, 0.0, 0.0};
    has_last_imu_ = false;
    gnss_rejection_streak_ = 0U;
    gnss_recovery_streak_ = 0U;
    mag_rejection_streak_ = 0U;
    imu_recovery_streak_ = 0U;
    optical_flow_active_ = false;
    initialized_ = true;
    return true;
}

bool NavigationEkf::configure_survivability(const NavigationSurvivabilityConfig& config) {
    if (!finite(config.gnss_mahalanobis_gate_sq) || config.gnss_mahalanobis_gate_sq <= 0.0 ||
        !finite(config.gnss_hard_jump_gate_sq) ||
        config.gnss_hard_jump_gate_sq < config.gnss_mahalanobis_gate_sq ||
        config.gnss_isolation_streak_limit == 0U ||
        config.gnss_recovery_streak_required == 0U ||
        !finite(config.mag_mahalanobis_gate_sq) || config.mag_mahalanobis_gate_sq <= 0.0 ||
        !finite(config.mag_norm_tolerance_fraction) ||
        config.mag_norm_tolerance_fraction <= 0.0 ||
        config.mag_isolation_streak_limit == 0U ||
        !finite(config.imu_shock_accel_limit_m_s2) || config.imu_shock_accel_limit_m_s2 <= gravity_m_s2 ||
        !finite(config.imu_shock_jerk_limit_m_s3) || config.imu_shock_jerk_limit_m_s3 <= 0.0 ||
        !finite(config.imu_shock_gyro_limit_rad_s) || config.imu_shock_gyro_limit_rad_s <= 0.0 ||
        config.imu_recovery_nominal_cycles == 0U ||
        !finite(config.optical_flow_min_quality) ||
        config.optical_flow_min_quality < 0.0 || config.optical_flow_min_quality > 1.0 ||
        !finite(config.optical_flow_mahalanobis_gate_sq) ||
        config.optical_flow_mahalanobis_gate_sq <= 0.0) {
        return false;
    }
    config_ = config;
    return true;
}

bool NavigationEkf::set_attitude(const Quaternion& attitude_body_to_ned, double yaw_variance_rad2) {
    if (!initialized_ || !finite_quaternion(attitude_body_to_ned) ||
        !finite(yaw_variance_rad2) || yaw_variance_rad2 <= 0.0) {
        return false;
    }
    const double qn = attitude_body_to_ned.w * attitude_body_to_ned.w +
                      attitude_body_to_ned.x * attitude_body_to_ned.x +
                      attitude_body_to_ned.y * attitude_body_to_ned.y +
                      attitude_body_to_ned.z * attitude_body_to_ned.z;
    if (qn < 1e-12) return false;
    estimate_.attitude_body_to_ned = normalize_quat(attitude_body_to_ned);
    diagnostics_.yaw_variance_rad2 = yaw_variance_rad2;
    return true;
}

void NavigationEkf::refresh_navigation_mode() {
    if (diagnostics_.imu_shock_active) {
        diagnostics_.mode = NavigationMode::ShockCoast;
    } else if (diagnostics_.gnss_isolated) {
        diagnostics_.mode = optical_flow_active_
            ? NavigationMode::OpticalFlowBaroInertial
            : NavigationMode::BaroInertialFallback;
    } else {
        diagnostics_.mode = NavigationMode::GnssInertial;
    }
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
    estimate_.position_ned_m = {next_state[0], next_state[1], next_state[2]};
    estimate_.velocity_ned_m_s = {next_state[3], next_state[4], next_state[5]};
    covariance_ = next_covariance;
    return true;
}

bool NavigationEkf::predict_imu(const Vector3D& accel_body_m_s2,
                                const Vector3D& gyro_body_rad_s,
                                double dt_seconds,
                                double acceleration_process_noise,
                                const Vector3D* backup_accel_body_m_s2,
                                const Vector3D* backup_gyro_body_rad_s) {
    if (!initialized_ || !finite(dt_seconds) || dt_seconds <= 0.0 || dt_seconds > 1.0 ||
        !finite(acceleration_process_noise) || acceleration_process_noise < 0.0) {
        return false;
    }

    auto is_imu_nominal = [&](const Vector3D& acc, const Vector3D& gyro) -> bool {
        if (!finite_vector(acc) || !finite_vector(gyro)) return false;
        if (vector_norm(acc) > config_.imu_shock_accel_limit_m_s2) return false;
        if (vector_norm(gyro) > config_.imu_shock_gyro_limit_rad_s) return false;
        if (has_last_imu_) {
            const Vector3D delta{
                acc.x - last_nominal_accel_body_.x,
                acc.y - last_nominal_accel_body_.y,
                acc.z - last_nominal_accel_body_.z
            };
            const double jerk = vector_norm(delta) / dt_seconds;
            if (jerk > config_.imu_shock_jerk_limit_m_s3) return false;
        }
        return true;
    };

    Vector3D active_acc = accel_body_m_s2;
    Vector3D active_gyro = gyro_body_rad_s;
    bool primary_shock = !is_imu_nominal(accel_body_m_s2, gyro_body_rad_s);
    double effective_noise = acceleration_process_noise;

    if (primary_shock) {
        ++diagnostics_.imu_shock_count;
        imu_recovery_streak_ = 0U;
        if (backup_accel_body_m_s2 != nullptr && backup_gyro_body_rad_s != nullptr &&
            is_imu_nominal(*backup_accel_body_m_s2, *backup_gyro_body_rad_s)) {
            active_acc = *backup_accel_body_m_s2;
            active_gyro = *backup_gyro_body_rad_s;
            diagnostics_.imu_isolated = true;
            diagnostics_.imu_shock_active = false;
            diagnostics_.backup_imu_active = true;
        } else {
            // Blast shockwave ride-through: freeze gravity tilt update and coast attitude/accel.
            diagnostics_.imu_shock_active = true;
            diagnostics_.imu_isolated = true;
            diagnostics_.backup_imu_active = false;
            active_acc = last_nominal_accel_body_;
            active_gyro = finite_vector(gyro_body_rad_s) &&
                          vector_norm(gyro_body_rad_s) <= config_.imu_shock_gyro_limit_rad_s
                              ? gyro_body_rad_s
                              : last_nominal_gyro_body_;
            effective_noise = std::max(acceleration_process_noise * 4.0, 2.0);
        }
    } else {
        diagnostics_.backup_imu_active = false;
        if (diagnostics_.imu_shock_active || diagnostics_.imu_isolated) {
            ++imu_recovery_streak_;
            if (imu_recovery_streak_ >= config_.imu_recovery_nominal_cycles) {
                diagnostics_.imu_shock_active = false;
                diagnostics_.imu_isolated = false;
            }
        }
        last_nominal_accel_body_ = active_acc;
        last_nominal_gyro_body_ = active_gyro;
        has_last_imu_ = true;
    }

    // Propagate attitude quaternion safely via gyro rates.
    estimate_.attitude_body_to_ned = propagate_quat(
        estimate_.attitude_body_to_ned, active_gyro, dt_seconds);
    diagnostics_.yaw_variance_rad2 += 0.002 * dt_seconds;

    // Gentle complementary gravity-tilt alignment ONLY when specific force is near 1g and not shocked.
    const double acc_norm = vector_norm(active_acc);
    if (config_.gravity_tilt_alignment && !diagnostics_.imu_shock_active && std::abs(acc_norm - gravity_m_s2) < 2.0 &&
        acc_norm > 1.0) {
        const Vector3D meas_up_ned = rotate_vec(
            estimate_.attitude_body_to_ned,
            {-active_acc.x / acc_norm, -active_acc.y / acc_norm, -active_acc.z / acc_norm});
        // Desired "up" in NED is (0, 0, -1). Cross product gives tilt correction axis in NED.
        const double err_n = meas_up_ned.y * (-1.0) - meas_up_ned.z * 0.0;
        const double err_e = meas_up_ned.z * 0.0 - meas_up_ned.x * (-1.0);
        const Vector3D corr_body = rotate_vec(
            conjugate_quat(estimate_.attitude_body_to_ned),
            {err_n, err_e, 0.0});
        const double gain = std::min(0.5, 2.5 * dt_seconds);
        estimate_.attitude_body_to_ned = propagate_quat(
            estimate_.attitude_body_to_ned,
            {corr_body.x * gain / dt_seconds, corr_body.y * gain / dt_seconds, 0.0},
            dt_seconds);
    }

    const Vector3D specific_force_ned = rotate_vec(estimate_.attitude_body_to_ned, active_acc);
    const Vector3D accel_ned{
        specific_force_ned.x,
        specific_force_ned.y,
        specific_force_ned.z + gravity_m_s2
    };
    refresh_navigation_mode();
    return predict(accel_ned, dt_seconds, effective_noise);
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

    estimate_.position_ned_m = {state[0], state[1], state[2]};
    estimate_.velocity_ned_m_s = {state[3], state[4], state[5]};
    covariance_ = next_covariance;
    return true;
}

bool NavigationEkf::update_gnss_position(const Vector3D& position,
                                         const Vector3D& variance) {
    if (!initialized_ || !finite_vector(position) || !finite_vector(variance) ||
        variance.x <= 0.0 || variance.y <= 0.0 || variance.z <= 0.0) {
        return false;
    }

    const std::array<double, 3> innov{
        position.x - estimate_.position_ned_m.x,
        position.y - estimate_.position_ned_m.y,
        position.z - estimate_.position_ned_m.z
    };
    const std::array<std::array<double, 3>, 3> s{{
        {at(covariance_, 0U, 0U) + variance.x, at(covariance_, 0U, 1U), at(covariance_, 0U, 2U)},
        {at(covariance_, 1U, 0U), at(covariance_, 1U, 1U) + variance.y, at(covariance_, 1U, 2U)},
        {at(covariance_, 2U, 0U), at(covariance_, 2U, 1U), at(covariance_, 2U, 2U) + variance.z}
    }};

    double dist_sq = 0.0;
    if (!mahalanobis_3x3(s, innov, dist_sq)) return false;
    diagnostics_.last_gnss_mahalanobis_sq = dist_sq;

    const double active_gate = diagnostics_.gnss_isolated
        ? config_.gnss_mahalanobis_gate_sq * 0.5
        : config_.gnss_mahalanobis_gate_sq;

    if (dist_sq > active_gate) {
        ++diagnostics_.gnss_rejected_count;
        ++gnss_rejection_streak_;
        gnss_recovery_streak_ = 0U;
        if (dist_sq >= config_.gnss_hard_jump_gate_sq ||
            gnss_rejection_streak_ >= config_.gnss_isolation_streak_limit) {
            diagnostics_.gnss_isolated = true;
        }
        refresh_navigation_mode();
        return false;
    }

    gnss_rejection_streak_ = 0U;
    if (diagnostics_.gnss_isolated) {
        ++gnss_recovery_streak_;
        if (gnss_recovery_streak_ < config_.gnss_recovery_streak_required) {
            refresh_navigation_mode();
            return false;
        }
        diagnostics_.gnss_isolated = false;
        gnss_recovery_streak_ = 0U;
    }

    const auto previous_estimate = estimate_;
    const auto previous_covariance = covariance_;
    if (update_scalar(0U, position.x, variance.x) &&
        update_scalar(1U, position.y, variance.y) &&
        update_scalar(2U, position.z, variance.z)) {
        refresh_navigation_mode();
        return true;
    }
    estimate_ = previous_estimate;
    covariance_ = previous_covariance;
    return false;
}

bool NavigationEkf::update_magnetometer(const Vector3D& mag_body,
                                        const Vector3D& mag_reference_ned,
                                        const Vector3D& measurement_variance) {
    if (!initialized_ || !finite_vector(mag_body) || !finite_vector(mag_reference_ned) ||
        !finite_vector(measurement_variance) ||
        measurement_variance.x <= 0.0 || measurement_variance.y <= 0.0 ||
        measurement_variance.z <= 0.0) {
        return false;
    }

    const double ref_norm = vector_norm(mag_reference_ned);
    const double body_norm = vector_norm(mag_body);
    if (ref_norm <= 1e-6 || body_norm <= 1e-6) return false;

    const double norm_mismatch = std::abs(body_norm - ref_norm) / ref_norm;
    if (norm_mismatch > config_.mag_norm_tolerance_fraction) {
        diagnostics_.last_mag_mahalanobis_sq = norm_mismatch * 100.0;
        ++diagnostics_.mag_rejected_count;
        ++mag_rejection_streak_;
        if (mag_rejection_streak_ >= config_.mag_isolation_streak_limit) {
            diagnostics_.mag_isolated = true;
        }
        return false;
    }

    // Compare expected body magnetic vector against measured body magnetic vector.
    const Vector3D expected_body = rotate_vec(
        conjugate_quat(estimate_.attitude_body_to_ned), mag_reference_ned);
    const double dx = mag_body.x - expected_body.x;
    const double dy = mag_body.y - expected_body.y;
    const double dz = mag_body.z - expected_body.z;
    const double yaw_proj_var = ref_norm * ref_norm * diagnostics_.yaw_variance_rad2;
    const double d2 = (dx * dx) / (measurement_variance.x + yaw_proj_var) +
                      (dy * dy) / (measurement_variance.y + yaw_proj_var) +
                      (dz * dz) / (measurement_variance.z + yaw_proj_var);
    diagnostics_.last_mag_mahalanobis_sq = d2;

    if (!finite(d2) || d2 > config_.mag_mahalanobis_gate_sq) {
        ++diagnostics_.mag_rejected_count;
        ++mag_rejection_streak_;
        if (mag_rejection_streak_ >= config_.mag_isolation_streak_limit) {
            diagnostics_.mag_isolated = true;
        }
        return false;
    }

    // Rotate measured body field to NED using current tilt (roll/pitch) to extract heading.
    const Vector3D meas_ned = rotate_vec(estimate_.attitude_body_to_ned, mag_body);
    const double meas_yaw = std::atan2(mag_reference_ned.y, mag_reference_ned.x) -
                            std::atan2(meas_ned.y, meas_ned.x);
    const double current_yaw = quat_yaw_rad(estimate_.attitude_body_to_ned);
    const double target_yaw = wrap_pi(current_yaw + meas_yaw);
    const double horiz_mag = std::hypot(mag_reference_ned.x, mag_reference_ned.y);
    const double yaw_meas_var = (horiz_mag > 1e-6)
        ? (measurement_variance.x + measurement_variance.y) / (horiz_mag * horiz_mag)
        : 0.05;
    return update_magnetometer_heading(target_yaw, std::max(1e-5, yaw_meas_var));
}

bool NavigationEkf::update_magnetometer_heading(double heading_rad, double variance_rad2) {
    if (!initialized_ || !finite(heading_rad) || !finite(variance_rad2) ||
        variance_rad2 <= 0.0) {
        return false;
    }

    const double current_yaw = quat_yaw_rad(estimate_.attitude_body_to_ned);
    const double innov = wrap_pi(heading_rad - current_yaw);
    const double innov_var = diagnostics_.yaw_variance_rad2 + variance_rad2;
    const double d2 = (innov * innov) / innov_var;
    diagnostics_.last_mag_mahalanobis_sq = d2;

    if (!finite(d2) || d2 > config_.mag_mahalanobis_gate_sq) {
        ++diagnostics_.mag_rejected_count;
        ++mag_rejection_streak_;
        if (mag_rejection_streak_ >= config_.mag_isolation_streak_limit) {
            diagnostics_.mag_isolated = true;
        }
        return false;
    }

    mag_rejection_streak_ = 0U;
    diagnostics_.mag_isolated = false;
    const double gain = diagnostics_.yaw_variance_rad2 / innov_var;
    const double delta_yaw = gain * innov;
    const double half = 0.5 * delta_yaw;
    const Quaternion dq{std::cos(half), 0.0, 0.0, std::sin(half)};
    const Quaternion q = estimate_.attitude_body_to_ned;
    estimate_.attitude_body_to_ned = normalize_quat({
        dq.w * q.w - dq.x * q.x - dq.y * q.y - dq.z * q.z,
        dq.w * q.x + dq.x * q.w + dq.y * q.z - dq.z * q.y,
        dq.w * q.y - dq.x * q.z + dq.y * q.w + dq.z * q.x,
        dq.w * q.z + dq.x * q.y - dq.y * q.x + dq.z * q.w
    });
    diagnostics_.yaw_variance_rad2 = std::max(1e-6, (1.0 - gain) * diagnostics_.yaw_variance_rad2);
    return true;
}

bool NavigationEkf::update_optical_flow(double flow_vx_body_m_s,
                                        double flow_vy_body_m_s,
                                        double agl_height_m,
                                        double quality,
                                        double velocity_variance_m2_s2) {
    if (!initialized_ || !finite(flow_vx_body_m_s) || !finite(flow_vy_body_m_s) ||
        !finite(agl_height_m) || agl_height_m <= 0.0 ||
        !finite(quality) || quality < config_.optical_flow_min_quality || quality > 1.0 ||
        !finite(velocity_variance_m2_s2) || velocity_variance_m2_s2 <= 0.0) {
        return false;
    }

    const Vector3D vel_ned = rotate_vec(
        estimate_.attitude_body_to_ned,
        {flow_vx_body_m_s, flow_vy_body_m_s, 0.0});
    const double y0 = vel_ned.x - estimate_.velocity_ned_m_s.x;
    const double y1 = vel_ned.y - estimate_.velocity_ned_m_s.y;
    const double effective_var = velocity_variance_m2_s2 / std::max(0.25, quality);
    double d2 = 0.0;
    if (!mahalanobis_2x2(at(covariance_, 3U, 3U) + effective_var,
                         at(covariance_, 3U, 4U),
                         at(covariance_, 4U, 4U) + effective_var,
                         y0, y1, d2)) {
        return false;
    }
    diagnostics_.last_flow_mahalanobis_sq = d2;
    if (d2 > config_.optical_flow_mahalanobis_gate_sq) {
        return false;
    }

    const auto previous_estimate = estimate_;
    const auto previous_covariance = covariance_;
    if (update_scalar(3U, vel_ned.x, effective_var) &&
        update_scalar(4U, vel_ned.y, effective_var)) {
        optical_flow_active_ = true;
        ++diagnostics_.optical_flow_updates;
        refresh_navigation_mode();
        return true;
    }
    estimate_ = previous_estimate;
    covariance_ = previous_covariance;
    return false;
}

bool NavigationEkf::update_barometric_altitude(double altitude_msl,
                                               double variance) {
    if (!finite(altitude_msl)) return false;
    if (!update_scalar(2U, -altitude_msl, variance)) return false;
    ++diagnostics_.baro_updates;
    refresh_navigation_mode();
    return true;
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

void NavigationEkf::reset_gnss_isolation() {
    diagnostics_.gnss_isolated = false;
    gnss_rejection_streak_ = 0U;
    gnss_recovery_streak_ = 0U;
    refresh_navigation_mode();
}

void NavigationEkf::reset_mag_isolation() {
    diagnostics_.mag_isolated = false;
    mag_rejection_streak_ = 0U;
}

double NavigationEkf::covariance(std::size_t row, std::size_t column) const {
    if (row >= dimension || column >= dimension) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return at(covariance_, row, column);
}

} // namespace CoreAI
