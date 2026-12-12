#ifndef SAFETY_FAILSAFE_MANAGER_HPP
#define SAFETY_FAILSAFE_MANAGER_HPP

#include "core_ai/flight_dynamics/six_dof.hpp"

#include <cstdint>

namespace Safety {

enum class FailsafeTier : std::uint8_t {
    Nominal = 0U,
    Stage1_RTL = 1U,
    Stage2_FlightTermination = 2U
};

enum FailsafeTriggerFlag : std::uint32_t {
    FailsafeNone = 0U,
    FailsafeGeofenceRadius = 1U << 0U,
    FailsafeGeofenceAltitude = 1U << 1U,
    FailsafeLowBattery = 1U << 2U,
    FailsafeAttitudeDivergence = 1U << 3U,
    FailsafeActuatorMultiFailure = 1U << 4U,
    FailsafeInvalidState = 1U << 5U
};

struct GeofenceConfig {
    CoreAI::Vector3D home_position_ned_m{0.0, 0.0, 0.0};
    double max_radius_m{500.0};
    double max_altitude_m{120.0};
    double rtl_transit_altitude_m{50.0};
};

struct FailsafeConfig {
    GeofenceConfig geofence{};
    double low_battery_voltage_v{21.2};
    double max_attitude_divergence_deg{75.0};
    std::uint32_t critical_actuator_failure_limit{2U};
    std::uint32_t stage1_debounce_cycles{1U};
    std::uint32_t stage2_debounce_cycles{1U};
    bool latch_stage1_rtl{true};
};

struct FailsafeInputs {
    CoreAI::Vector3D position_ned_m{};
    CoreAI::Quaternion attitude_body_to_ned{1.0, 0.0, 0.0, 0.0};
    double battery_voltage_v{24.0};
    std::uint32_t failed_actuator_count{0U};
    bool armed{true};
};

struct FailsafeDecision {
    FailsafeTier tier{FailsafeTier::Nominal};
    std::uint32_t trigger_mask{FailsafeNone};
    bool geofence_breached{false};
    bool rtl_active{false};
    bool esc_motor_kill{false};
    bool parachute_deploy_trigger{false};
    double horizontal_distance_from_home_m{0.0};
    double altitude_above_home_m{0.0};
    double tilt_angle_deg{0.0};
    CoreAI::Vector3D rtl_target_ned_m{};
    std::uint32_t transition_count{0U};
    const char* reason{"Nominal flight within 3D geofence"};
};

// 3-Tier Failsafe State Machine with Cylindrical 3D Geofence Enforcement.
// Zero dynamic memory allocation for deterministic 5 kHz execution.
class FailsafeManager {
public:
    bool configure(const FailsafeConfig& config);
    void reset();
    bool acknowledge_reset(bool disarmed, bool faults_cleared);

    FailsafeDecision evaluate(const FailsafeInputs& inputs);

    FailsafeTier current_tier() const { return current_tier_; }
    const FailsafeDecision& last_decision() const { return last_decision_; }

private:
    FailsafeConfig config_{};
    FailsafeTier current_tier_{FailsafeTier::Nominal};
    FailsafeDecision last_decision_{};
    std::uint32_t stage1_streak_{0U};
    std::uint32_t stage2_streak_{0U};
    std::uint32_t transition_count_{0U};
    bool configured_{true};
};

} // namespace Safety

#endif
