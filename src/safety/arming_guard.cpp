#include "safety/arming_guard.hpp"

#include <algorithm>
#include <cmath>

namespace Safety {
namespace {

bool finite(double v) {
    return std::isfinite(v);
}

bool finite_vec(const CoreAI::Vector3D& v) {
    return finite(v.x) && finite(v.y) && finite(v.z);
}

double vec_norm(const CoreAI::Vector3D& v) {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

bool heartbeat_fresh(std::uint64_t now_ms, std::uint64_t last_ms, std::uint64_t timeout_ms) {
    if (last_ms == 0ULL && timeout_ms == 0ULL) return true;
    if (now_ms < last_ms) return false;
    return (now_ms - last_ms) <= timeout_ms;
}

} // namespace

bool ArmingGuard::configure(const ArmingConfig& config) {
    if (!finite(config.max_gyro_bias_delta_rad_s) || config.max_gyro_bias_delta_rad_s <= 0.0 ||
        !finite(config.max_gyro_bias_magnitude_rad_s) || config.max_gyro_bias_magnitude_rad_s <= 0.0 ||
        config.gyro_convergence_samples_required == 0U ||
        !finite(config.max_ekf_position_variance_m2) || config.max_ekf_position_variance_m2 <= 0.0 ||
        !finite(config.max_ekf_velocity_variance_m2_s2) || config.max_ekf_velocity_variance_m2_s2 <= 0.0 ||
        !finite(config.max_ekf_attitude_variance_rad2) || config.max_ekf_attitude_variance_rad2 <= 0.0 ||
        !finite(config.min_battery_voltage_v) || !finite(config.max_battery_voltage_v) ||
        config.min_battery_voltage_v <= 0.0 ||
        config.min_battery_voltage_v >= config.max_battery_voltage_v ||
        config.heartbeat_timeout_ms == 0ULL) {
        configured_ = false;
        return false;
    }
    config_ = config;
    configured_ = true;
    reset();
    return true;
}

void ArmingGuard::reset() {
    armed_ = false;
    has_prev_bias_ = false;
    converged_samples_ = 0U;
    prev_gyro_bias_ = {};
    last_status_ = ArmingStatus{};
}

void ArmingGuard::disarm(const char* reason) {
    armed_ = false;
    last_status_.armed = false;
    last_status_.reason = reason != nullptr ? reason : "Disarmed";
}

ArmingStatus ArmingGuard::update(const ArmingInputs& inputs) {
    ArmingStatus status{};
    status.armed = armed_;

    if (!configured_ || !finite_vec(inputs.gyro_bias_rad_s) ||
        !finite(inputs.ekf_position_variance_max_m2) ||
        !finite(inputs.ekf_velocity_variance_max_m2_s2) ||
        !finite(inputs.ekf_attitude_variance_rad2) ||
        !finite(inputs.battery_voltage_v)) {
        status.block_mask |= ArmBlockInvalidInput;
        status.reason = "Arming blocked: invalid non-finite telemetry input";
        last_status_ = status;
        return status;
    }

    // (a) IMU gyro bias convergence check.
    if (!inputs.gyro_sample_valid ||
        vec_norm(inputs.gyro_bias_rad_s) > config_.max_gyro_bias_magnitude_rad_s) {
        converged_samples_ = 0U;
        has_prev_bias_ = false;
    } else {
        if (has_prev_bias_) {
            const CoreAI::Vector3D delta{
                inputs.gyro_bias_rad_s.x - prev_gyro_bias_.x,
                inputs.gyro_bias_rad_s.y - prev_gyro_bias_.y,
                inputs.gyro_bias_rad_s.z - prev_gyro_bias_.z
            };
            if (vec_norm(delta) <= config_.max_gyro_bias_delta_rad_s) {
                if (converged_samples_ < config_.gyro_convergence_samples_required) {
                    ++converged_samples_;
                }
            } else {
                converged_samples_ = 0U;
            }
        } else {
            converged_samples_ = 1U;
        }
        prev_gyro_bias_ = inputs.gyro_bias_rad_s;
        has_prev_bias_ = true;
    }
    status.converged_samples = converged_samples_;
    status.gyro_bias_converged = converged_samples_ >= config_.gyro_convergence_samples_required;
    if (!status.gyro_bias_converged) {
        status.block_mask |= ArmBlockGyroBiasUnconverged;
    }

    // (b) EKF attitude / velocity / position covariance gate.
    if (!inputs.ekf_initialized) {
        status.block_mask |= ArmBlockEkfUninitialized;
    }
    if (inputs.ekf_imu_shock_active) {
        status.block_mask |= ArmBlockImuShockActive;
    }
    const bool cov_in_bounds = inputs.ekf_initialized &&
        !inputs.ekf_imu_shock_active &&
        inputs.ekf_position_variance_max_m2 >= 0.0 &&
        inputs.ekf_velocity_variance_max_m2_s2 >= 0.0 &&
        inputs.ekf_attitude_variance_rad2 >= 0.0 &&
        inputs.ekf_position_variance_max_m2 <= config_.max_ekf_position_variance_m2 &&
        inputs.ekf_velocity_variance_max_m2_s2 <= config_.max_ekf_velocity_variance_m2_s2 &&
        inputs.ekf_attitude_variance_rad2 <= config_.max_ekf_attitude_variance_rad2;
    status.ekf_covariance_ok = cov_in_bounds;
    if (!cov_in_bounds && inputs.ekf_initialized && !inputs.ekf_imu_shock_active) {
        status.block_mask |= ArmBlockEkfCovarianceHigh;
    }

    // (c) Battery voltage range check.
    status.battery_nominal = inputs.battery_voltage_v >= config_.min_battery_voltage_v &&
                             inputs.battery_voltage_v <= config_.max_battery_voltage_v;
    if (!status.battery_nominal) {
        status.block_mask |= ArmBlockBatteryOutOfRange;
    }

    // (d) RC / GCS heartbeat check.
    const bool rc_ok = inputs.last_rc_heartbeat_ms > 0ULL &&
                       heartbeat_fresh(inputs.now_ms, inputs.last_rc_heartbeat_ms,
                                       config_.heartbeat_timeout_ms);
    const bool gcs_ok = inputs.last_gcs_heartbeat_ms > 0ULL &&
                        heartbeat_fresh(inputs.now_ms, inputs.last_gcs_heartbeat_ms,
                                        config_.heartbeat_timeout_ms);
    status.heartbeat_active = config_.require_both_heartbeats ? (rc_ok && gcs_ok) : (rc_ok || gcs_ok);
    if (!status.heartbeat_active) {
        status.block_mask |= ArmBlockHeartbeatLost;
    }

    if (inputs.safety_inhibit) {
        status.block_mask |= ArmBlockSafetyInhibit;
    }

    status.preflight_passed = (status.block_mask == ArmBlockNone);

    if (!armed_ && inputs.arm_requested) {
        if (status.preflight_passed) {
            armed_ = true;
            status.armed = true;
            status.reason = "Armed: all pre-flight health gates passed";
        } else if ((status.block_mask & ArmBlockGyroBiasUnconverged) != 0U) {
            status.reason = "Arming blocked: IMU gyro bias not converged";
        } else if ((status.block_mask & (ArmBlockEkfUninitialized | ArmBlockEkfCovarianceHigh | ArmBlockImuShockActive)) != 0U) {
            status.reason = "Arming blocked: EKF covariance or IMU health gate failed";
        } else if ((status.block_mask & ArmBlockBatteryOutOfRange) != 0U) {
            status.reason = "Arming blocked: battery voltage outside nominal range";
        } else if ((status.block_mask & ArmBlockHeartbeatLost) != 0U) {
            status.reason = "Arming blocked: RC/GCS heartbeat timeout";
        } else {
            status.reason = "Arming blocked: safety supervisor inhibit active";
        }
    } else if (armed_) {
        status.armed = true;
        status.reason = status.preflight_passed
            ? "Armed: nominal"
            : "Armed: pre-flight advisory active (flight monitor active)";
    } else {
        status.reason = status.preflight_passed
            ? "Disarmed: pre-flight healthy, ready to arm"
            : "Disarmed: pre-flight health gates incomplete";
    }

    last_status_ = status;
    return status;
}

ArmingStatus ArmingGuard::update_from_ekf(const CoreAI::NavigationEkf& ekf,
                                          const CoreAI::Vector3D& gyro_bias_rad_s,
                                          bool gyro_sample_valid,
                                          double battery_voltage_v,
                                          std::uint64_t now_ms,
                                          std::uint64_t last_rc_heartbeat_ms,
                                          std::uint64_t last_gcs_heartbeat_ms,
                                          bool safety_inhibit,
                                          bool arm_requested) {
    ArmingInputs inputs{};
    inputs.gyro_bias_rad_s = gyro_bias_rad_s;
    inputs.gyro_sample_valid = gyro_sample_valid;
    inputs.ekf_initialized = ekf.initialized();
    inputs.ekf_imu_shock_active = ekf.diagnostics().imu_shock_active;
    if (ekf.initialized()) {
        inputs.ekf_position_variance_max_m2 = std::max({
            ekf.covariance(0U, 0U), ekf.covariance(1U, 1U), ekf.covariance(2U, 2U)
        });
        inputs.ekf_velocity_variance_max_m2_s2 = std::max({
            ekf.covariance(3U, 3U), ekf.covariance(4U, 4U), ekf.covariance(5U, 5U)
        });
        inputs.ekf_attitude_variance_rad2 = ekf.diagnostics().yaw_variance_rad2;
    }
    inputs.battery_voltage_v = battery_voltage_v;
    inputs.now_ms = now_ms;
    inputs.last_rc_heartbeat_ms = last_rc_heartbeat_ms;
    inputs.last_gcs_heartbeat_ms = last_gcs_heartbeat_ms;
    inputs.safety_inhibit = safety_inhibit;
    inputs.arm_requested = arm_requested;
    return update(inputs);
}

} // namespace Safety
