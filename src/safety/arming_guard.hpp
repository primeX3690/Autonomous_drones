#ifndef SAFETY_ARMING_GUARD_HPP
#define SAFETY_ARMING_GUARD_HPP

#include "core_ai/flight_dynamics/six_dof.hpp"
#include "core_ai/sensor_fusion/navigation_ekf.hpp"

#include <cstdint>

namespace Safety {

enum ArmingBlockFlag : std::uint32_t {
    ArmBlockNone = 0U,
    ArmBlockInvalidInput = 1U << 0U,
    ArmBlockGyroBiasUnconverged = 1U << 1U,
    ArmBlockEkfUninitialized = 1U << 2U,
    ArmBlockEkfCovarianceHigh = 1U << 3U,
    ArmBlockImuShockActive = 1U << 4U,
    ArmBlockBatteryOutOfRange = 1U << 5U,
    ArmBlockHeartbeatLost = 1U << 6U,
    ArmBlockSafetyInhibit = 1U << 7U
};

struct ArmingConfig {
    double max_gyro_bias_delta_rad_s{0.002};
    double max_gyro_bias_magnitude_rad_s{0.05};
    std::uint32_t gyro_convergence_samples_required{50U};
    double max_ekf_position_variance_m2{4.0};
    double max_ekf_velocity_variance_m2_s2{0.5};
    double max_ekf_attitude_variance_rad2{0.05};
    double min_battery_voltage_v{21.0};
    double max_battery_voltage_v{25.8};
    std::uint64_t heartbeat_timeout_ms{1000ULL};
    bool require_both_heartbeats{false};
};

struct ArmingInputs {
    CoreAI::Vector3D gyro_bias_rad_s{};
    bool gyro_sample_valid{true};
    double ekf_position_variance_max_m2{0.0};
    double ekf_velocity_variance_max_m2_s2{0.0};
    double ekf_attitude_variance_rad2{0.0};
    bool ekf_initialized{true};
    bool ekf_imu_shock_active{false};
    double battery_voltage_v{24.0};
    std::uint64_t now_ms{0ULL};
    std::uint64_t last_rc_heartbeat_ms{0ULL};
    std::uint64_t last_gcs_heartbeat_ms{0ULL};
    bool safety_inhibit{false};
    bool arm_requested{false};
};

struct ArmingStatus {
    bool armed{false};
    bool preflight_passed{false};
    bool gyro_bias_converged{false};
    bool ekf_covariance_ok{false};
    bool battery_nominal{false};
    bool heartbeat_active{false};
    std::uint32_t block_mask{ArmBlockNone};
    std::uint32_t converged_samples{0U};
    const char* reason{"Disarmed: pre-flight checks pending"};
};

// Zero-allocation Pre-Flight Health Gate & Motor Arming Interlock.
class ArmingGuard {
public:
    bool configure(const ArmingConfig& config);
    void reset();
    void disarm(const char* reason = "Disarmed by safety command");

    ArmingStatus update(const ArmingInputs& inputs);
    ArmingStatus update_from_ekf(const CoreAI::NavigationEkf& ekf,
                                 const CoreAI::Vector3D& gyro_bias_rad_s,
                                 bool gyro_sample_valid,
                                 double battery_voltage_v,
                                 std::uint64_t now_ms,
                                 std::uint64_t last_rc_heartbeat_ms,
                                 std::uint64_t last_gcs_heartbeat_ms,
                                 bool safety_inhibit,
                                 bool arm_requested);

    bool is_armed() const { return armed_; }
    const ArmingStatus& status() const { return last_status_; }

private:
    ArmingConfig config_{};
    ArmingStatus last_status_{};
    CoreAI::Vector3D prev_gyro_bias_{};
    bool has_prev_bias_{false};
    std::uint32_t converged_samples_{0U};
    bool armed_{false};
    bool configured_{true};
};

} // namespace Safety

#endif
