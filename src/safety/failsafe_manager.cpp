#include "safety/failsafe_manager.hpp"

#include <algorithm>
#include <cmath>

namespace Safety {
namespace {

constexpr double rad_to_deg = 57.2957795130823208768;

bool finite(double v) {
    return std::isfinite(v);
}

bool finite_vec(const CoreAI::Vector3D& v) {
    return finite(v.x) && finite(v.y) && finite(v.z);
}

bool finite_quat(const CoreAI::Quaternion& q) {
    return finite(q.w) && finite(q.x) && finite(q.y) && finite(q.z);
}

// Computes total body-vertical tilt angle relative to NED vertical (0 deg = level, 180 deg = inverted).
bool compute_tilt_deg(const CoreAI::Quaternion& q_in, double& tilt_deg_out) {
    const double norm = std::sqrt(q_in.w * q_in.w + q_in.x * q_in.x +
                                  q_in.y * q_in.y + q_in.z * q_in.z);
    if (!finite(norm) || norm <= 1e-12) return false;
    const double w = q_in.w / norm;
    const double x = q_in.x / norm;
    const double y = q_in.y / norm;
    const double z = q_in.z / norm;
    // R_33 element of body-to-NED rotation matrix = 1 - 2*(x^2 + y^2) = w^2 - x^2 - y^2 + z^2.
    const double cos_tilt = std::clamp(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0);
    // Also verify Euler roll/pitch magnitude for explicit consistency.
    const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    const double pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
    const double total_tilt = std::acos(cos_tilt) * rad_to_deg;
    const double max_axis = std::max(std::abs(roll), std::abs(pitch)) * rad_to_deg;
    tilt_deg_out = std::max(total_tilt, max_axis);
    return finite(tilt_deg_out);
}

} // namespace

bool FailsafeManager::configure(const FailsafeConfig& config) {
    if (!finite_vec(config.geofence.home_position_ned_m) ||
        !finite(config.geofence.max_radius_m) || config.geofence.max_radius_m <= 0.0 ||
        !finite(config.geofence.max_altitude_m) || config.geofence.max_altitude_m <= 0.0 ||
        !finite(config.geofence.rtl_transit_altitude_m) ||
        config.geofence.rtl_transit_altitude_m <= 0.0 ||
        config.geofence.rtl_transit_altitude_m > config.geofence.max_altitude_m ||
        !finite(config.low_battery_voltage_v) || config.low_battery_voltage_v <= 0.0 ||
        !finite(config.max_attitude_divergence_deg) ||
        config.max_attitude_divergence_deg <= 0.0 ||
        config.max_attitude_divergence_deg >= 180.0 ||
        config.critical_actuator_failure_limit == 0U ||
        config.stage1_debounce_cycles == 0U ||
        config.stage2_debounce_cycles == 0U) {
        configured_ = false;
        return false;
    }
    config_ = config;
    configured_ = true;
    reset();
    return true;
}

void FailsafeManager::reset() {
    current_tier_ = FailsafeTier::Nominal;
    last_decision_ = FailsafeDecision{};
    stage1_streak_ = 0U;
    stage2_streak_ = 0U;
    transition_count_ = 0U;
}

bool FailsafeManager::acknowledge_reset(bool disarmed, bool faults_cleared) {
    if (!disarmed || !faults_cleared) return false;
    current_tier_ = FailsafeTier::Nominal;
    stage1_streak_ = 0U;
    stage2_streak_ = 0U;
    last_decision_.tier = FailsafeTier::Nominal;
    last_decision_.esc_motor_kill = false;
    last_decision_.parachute_deploy_trigger = false;
    last_decision_.rtl_active = false;
    last_decision_.reason = "Failsafe reset acknowledged on ground";
    return true;
}

FailsafeDecision FailsafeManager::evaluate(const FailsafeInputs& inputs) {
    FailsafeDecision decision{};
    decision.transition_count = transition_count_;

    if (!configured_ || !finite_vec(inputs.position_ned_m) ||
        !finite_quat(inputs.attitude_body_to_ned) ||
        !finite(inputs.battery_voltage_v)) {
        decision.trigger_mask |= FailsafeInvalidState;
        current_tier_ = FailsafeTier::Stage2_FlightTermination;
        ++transition_count_;
        decision.tier = current_tier_;
        decision.esc_motor_kill = true;
        decision.parachute_deploy_trigger = inputs.armed; // never fire on the bench
        decision.transition_count = transition_count_;
        decision.reason = "Stage 2 Flight Termination: non-finite flight state";
        last_decision_ = decision;
        return decision;
    }

    const double dn = inputs.position_ned_m.x - config_.geofence.home_position_ned_m.x;
    const double de = inputs.position_ned_m.y - config_.geofence.home_position_ned_m.y;
    const double horiz_dist_m = std::hypot(dn, de);
    // NED Z is down: altitude above home = -(z - home_z).
    const double alt_above_home_m = -(inputs.position_ned_m.z - config_.geofence.home_position_ned_m.z);
    decision.horizontal_distance_from_home_m = horiz_dist_m;
    decision.altitude_above_home_m = alt_above_home_m;

    double tilt_deg = 0.0;
    const bool valid_tilt = compute_tilt_deg(inputs.attitude_body_to_ned, tilt_deg);
    decision.tilt_angle_deg = valid_tilt ? tilt_deg : 180.0;

    // Evaluate Stage 2 conditions (unrecoverable attitude divergence or >= 2 critical actuator failures).
    bool stage2_condition = false;
    if (!valid_tilt || decision.tilt_angle_deg > config_.max_attitude_divergence_deg) {
        decision.trigger_mask |= FailsafeAttitudeDivergence;
        stage2_condition = true;
    }
    if (inputs.failed_actuator_count >= config_.critical_actuator_failure_limit) {
        decision.trigger_mask |= FailsafeActuatorMultiFailure;
        stage2_condition = true;
    }

    // Evaluate Stage 1 conditions (3D cylindrical geofence breach or low battery).
    bool stage1_condition = false;
    if (horiz_dist_m > config_.geofence.max_radius_m) {
        decision.trigger_mask |= FailsafeGeofenceRadius;
        decision.geofence_breached = true;
        stage1_condition = true;
    }
    if (alt_above_home_m > config_.geofence.max_altitude_m) {
        decision.trigger_mask |= FailsafeGeofenceAltitude;
        decision.geofence_breached = true;
        stage1_condition = true;
    }
    if (inputs.battery_voltage_v <= config_.low_battery_voltage_v) {
        decision.trigger_mask |= FailsafeLowBattery;
        stage1_condition = true;
    }

    if (stage2_condition) {
        ++stage2_streak_;
    } else {
        stage2_streak_ = 0U;
    }

    if (stage1_condition) {
        ++stage1_streak_;
    } else {
        stage1_streak_ = 0U;
    }

    // Deterministic state machine transitions (Stage 2 latches until ground reset).
    FailsafeTier next_tier = current_tier_;
    if (current_tier_ == FailsafeTier::Stage2_FlightTermination) {
        next_tier = FailsafeTier::Stage2_FlightTermination;
    } else if (stage2_streak_ >= config_.stage2_debounce_cycles && inputs.armed) {
        next_tier = FailsafeTier::Stage2_FlightTermination;
    } else if (stage2_streak_ >= config_.stage2_debounce_cycles &&
               (decision.trigger_mask & FailsafeActuatorMultiFailure) != 0U) {
        next_tier = FailsafeTier::Stage2_FlightTermination;
    } else if (current_tier_ == FailsafeTier::Stage1_RTL && config_.latch_stage1_rtl) {
        next_tier = FailsafeTier::Stage1_RTL;
    } else if (stage1_streak_ >= config_.stage1_debounce_cycles) {
        next_tier = FailsafeTier::Stage1_RTL;
    } else {
        next_tier = FailsafeTier::Nominal;
    }

    if (next_tier != current_tier_) {
        ++transition_count_;
        current_tier_ = next_tier;
    }

    decision.tier = current_tier_;
    decision.transition_count = transition_count_;

    // Compute safe RTL transit altitude clamped inside geofence ceiling.
    const double safe_rtl_alt = std::min(
        config_.geofence.max_altitude_m - 1.0,
        std::max(alt_above_home_m, config_.geofence.rtl_transit_altitude_m));
    decision.rtl_target_ned_m = {
        config_.geofence.home_position_ned_m.x,
        config_.geofence.home_position_ned_m.y,
        config_.geofence.home_position_ned_m.z - std::max(1.0, safe_rtl_alt)
    };

    switch (current_tier_) {
        case FailsafeTier::Stage2_FlightTermination:
            decision.esc_motor_kill = true;
            decision.parachute_deploy_trigger = inputs.armed; // never fire on the bench
            decision.rtl_active = false;
            if ((decision.trigger_mask & FailsafeActuatorMultiFailure) != 0U) {
                decision.reason = "Stage 2 Termination: multi-actuator failure -> ESC kill & parachute deploy";
            } else if ((decision.trigger_mask & FailsafeAttitudeDivergence) != 0U) {
                decision.reason = "Stage 2 Termination: attitude divergence > 75 deg -> ESC kill & parachute deploy";
            } else {
                decision.reason = "Stage 2 Termination latched -> ESC kill & parachute deploy";
            }
            break;

        case FailsafeTier::Stage1_RTL:
            decision.rtl_active = true;
            decision.esc_motor_kill = false;
            decision.parachute_deploy_trigger = false;
            if (decision.geofence_breached) {
                decision.reason = "Stage 1 RTL: 3D cylindrical geofence breached -> autonomous RTL";
            } else if ((decision.trigger_mask & FailsafeLowBattery) != 0U) {
                decision.reason = "Stage 1 RTL: low battery threshold -> autonomous RTL";
            } else {
                decision.reason = "Stage 1 RTL active: returning to launch at safe transit altitude";
            }
            break;

        case FailsafeTier::Nominal:
            decision.reason = "Nominal flight within 3D geofence";
            break;
    }

    last_decision_ = decision;
    return decision;
}

} // namespace Safety
