#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/sensor_fusion/navigation_ekf.hpp"
#include "platform/realtime_timer.hpp"
#include "safety/arming_guard.hpp"
#include "safety/failsafe_manager.hpp"

#include <cassert>
#include <cmath>

namespace {
CoreAI::Quaternion roll_quat_deg(double roll_deg) {
    const double half = 0.5 * roll_deg * (3.14159265358979323846 / 180.0);
    return {std::cos(half), std::sin(half), 0.0, 0.0};
}
} // namespace

int main() {
    // 1. Pre-flight ArmingGuard tests.
    Safety::ArmingGuard guard;
    Safety::ArmingConfig arm_cfg{};
    arm_cfg.gyro_convergence_samples_required = 5U;
    arm_cfg.min_battery_voltage_v = 21.0;
    arm_cfg.max_battery_voltage_v = 25.8;
    arm_cfg.heartbeat_timeout_ms = 500ULL;
    assert(guard.configure(arm_cfg));

    Safety::ArmingInputs in{};
    in.gyro_bias_rad_s = {0.001, -0.001, 0.0005};
    in.ekf_position_variance_max_m2 = 0.8;
    in.ekf_velocity_variance_max_m2_s2 = 0.1;
    in.ekf_attitude_variance_rad2 = 0.01;
    in.ekf_initialized = true;
    in.battery_voltage_v = 24.2;
    in.now_ms = 1000ULL;
    in.last_rc_heartbeat_ms = 950ULL;
    in.last_gcs_heartbeat_ms = 900ULL;
    in.arm_requested = true;

    // (a) Blocked while gyro bias has not yet converged (requires 5 stable samples).
    for (int i = 0; i < 4; ++i) {
        auto st = guard.update(in);
        assert(!st.armed);
        assert(!st.gyro_bias_converged);
        assert((st.block_mask & Safety::ArmBlockGyroBiasUnconverged) != 0U);
    }

    // Converge gyro bias on 5th sample, but inject high EKF velocity covariance (b).
    in.ekf_velocity_variance_max_m2_s2 = 1.5;
    auto st = guard.update(in);
    assert(st.gyro_bias_converged);
    assert(!st.armed);
    assert(!st.ekf_covariance_ok);
    assert((st.block_mask & Safety::ArmBlockEkfCovarianceHigh) != 0U);

    // Fix EKF covariance, inject undervoltage battery (c).
    in.ekf_velocity_variance_max_m2_s2 = 0.1;
    in.battery_voltage_v = 19.5;
    st = guard.update(in);
    assert(!st.armed);
    assert(!st.battery_nominal);
    assert((st.block_mask & Safety::ArmBlockBatteryOutOfRange) != 0U);

    // Fix battery, inject lost RC/GCS heartbeat (d).
    in.battery_voltage_v = 24.2;
    in.now_ms = 2500ULL; // > 500ms timeout since 950/900
    st = guard.update(in);
    assert(!st.armed);
    assert(!st.heartbeat_active);
    assert((st.block_mask & Safety::ArmBlockHeartbeatLost) != 0U);

    // All 4 gates healthy via live NavigationEkf -> arming succeeds with zero allocations.
    CoreAI::NavigationEkf ekf;
    assert(ekf.initialize({{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}},
                          {0.5, 0.5, 0.5}, {0.1, 0.1, 0.1}));
    assert(ekf.set_attitude({1.0, 0.0, 0.0, 0.0}, 0.01));
    {
        Platform::RealtimeAllocationGuard alloc_guard;
        st = guard.update_from_ekf(ekf, in.gyro_bias_rad_s, true, 24.2,
                                   2500ULL, 2450ULL, 2400ULL, false, true);
        assert(!alloc_guard.violated());
    }
    assert(st.preflight_passed);
    assert(st.armed);
    assert(guard.is_armed());
    guard.disarm();
    assert(!guard.is_armed());

    // 2. 3D Geofence & Multi-Stage FailsafeManager tests.
    Safety::FailsafeManager fs;
    Safety::FailsafeConfig fs_cfg{};
    fs_cfg.geofence.home_position_ned_m = {0.0, 0.0, 0.0};
    fs_cfg.geofence.max_radius_m = 400.0;
    fs_cfg.geofence.max_altitude_m = 100.0;
    fs_cfg.geofence.rtl_transit_altitude_m = 45.0;
    fs_cfg.low_battery_voltage_v = 21.2;
    fs_cfg.max_attitude_divergence_deg = 75.0;
    fs_cfg.critical_actuator_failure_limit = 2U;
    assert(fs.configure(fs_cfg));

    // Nominal flight inside 3D geofence.
    Safety::FailsafeInputs f_in{};
    f_in.position_ned_m = {120.0, -80.0, -40.0}; // radius ~144m, alt 40m
    f_in.attitude_body_to_ned = roll_quat_deg(12.0);
    f_in.battery_voltage_v = 23.8;
    f_in.failed_actuator_count = 0U;
    f_in.armed = true;

    Safety::FailsafeDecision dec{};
    {
        Platform::RealtimeAllocationGuard alloc_guard;
        dec = fs.evaluate(f_in);
        assert(!alloc_guard.violated());
    }
    assert(dec.tier == Safety::FailsafeTier::Nominal);
    assert(!dec.geofence_breached && !dec.rtl_active);
    assert(!dec.esc_motor_kill && !dec.parachute_deploy_trigger);

    // Stage 1: Horizontal geofence radius breach (> 400m) -> RTL at safe transit altitude.
    f_in.position_ned_m = {350.0, 250.0, -30.0}; // radius ~430.1m
    dec = fs.evaluate(f_in);
    assert(dec.tier == Safety::FailsafeTier::Stage1_RTL);
    assert(dec.geofence_breached);
    assert(dec.rtl_active);
    assert(!dec.esc_motor_kill && !dec.parachute_deploy_trigger);
    assert(std::abs(dec.rtl_target_ned_m.z - (-45.0)) < 1e-6);

    // Reset and test Stage 1 altitude ceiling breach (> 100m).
    assert(fs.acknowledge_reset(true, true));
    f_in.position_ned_m = {10.0, 10.0, -105.0};
    dec = fs.evaluate(f_in);
    assert(dec.tier == Safety::FailsafeTier::Stage1_RTL);
    assert((dec.trigger_mask & Safety::FailsafeGeofenceAltitude) != 0U);

    // Reset and test Stage 1 low battery -> RTL.
    assert(fs.acknowledge_reset(true, true));
    f_in.position_ned_m = {10.0, 10.0, -40.0};
    f_in.battery_voltage_v = 20.9;
    dec = fs.evaluate(f_in);
    assert(dec.tier == Safety::FailsafeTier::Stage1_RTL);
    assert((dec.trigger_mask & Safety::FailsafeLowBattery) != 0U);

    // Stage 2 escalation during RTL: attitude divergence > 75 deg -> ESC kill + parachute deploy.
    f_in.attitude_body_to_ned = roll_quat_deg(82.0);
    dec = fs.evaluate(f_in);
    assert(dec.tier == Safety::FailsafeTier::Stage2_FlightTermination);
    assert(dec.esc_motor_kill);
    assert(dec.parachute_deploy_trigger);
    assert((dec.trigger_mask & Safety::FailsafeAttitudeDivergence) != 0U);

    // Verify Stage 2 remains latched even if attitude returns level, until ground reset.
    f_in.attitude_body_to_ned = roll_quat_deg(0.0);
    f_in.battery_voltage_v = 24.5;
    dec = fs.evaluate(f_in);
    assert(dec.tier == Safety::FailsafeTier::Stage2_FlightTermination);
    assert(dec.esc_motor_kill && dec.parachute_deploy_trigger);
    assert(!fs.acknowledge_reset(false, true)); // blocked while armed

    // Reset and test Stage 2 via >= 2 critical actuator failures.
    assert(fs.acknowledge_reset(true, true));
    f_in.failed_actuator_count = 2U;
    dec = fs.evaluate(f_in);
    assert(dec.tier == Safety::FailsafeTier::Stage2_FlightTermination);
    assert(dec.esc_motor_kill && dec.parachute_deploy_trigger);
    assert((dec.trigger_mask & Safety::FailsafeActuatorMultiFailure) != 0U);

    return 0;
}
