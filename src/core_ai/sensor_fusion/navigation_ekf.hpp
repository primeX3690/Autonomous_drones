#ifndef CORE_AI_SENSOR_FUSION_NAVIGATION_EKF_HPP
#define CORE_AI_SENSOR_FUSION_NAVIGATION_EKF_HPP

#include "core_ai/flight_dynamics/six_dof.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

namespace CoreAI {

enum class NavigationMode : std::uint8_t {
    GnssInertial = 0U,
    OpticalFlowBaroInertial = 1U,
    BaroInertialFallback = 2U,
    ShockCoast = 3U
};

struct NavigationEstimate {
    Vector3D position_ned_m{};
    Vector3D velocity_ned_m_s{};
    Quaternion attitude_body_to_ned{1.0, 0.0, 0.0, 0.0};
};

struct NavigationSurvivabilityConfig {
    double gnss_mahalanobis_gate_sq{16.266};
    double gnss_hard_jump_gate_sq{100.0};
    std::uint32_t gnss_isolation_streak_limit{3U};
    std::uint32_t gnss_recovery_streak_required{5U};
    double mag_mahalanobis_gate_sq{16.266};
    double mag_norm_tolerance_fraction{0.35};
    std::uint32_t mag_isolation_streak_limit{3U};
    double imu_shock_accel_limit_m_s2{6.0 * 9.80665};
    double imu_shock_jerk_limit_m_s3{250.0};
    double imu_shock_gyro_limit_rad_s{20.0};
    std::uint32_t imu_recovery_nominal_cycles{10U};
    // Disable for thrust-borne flight: a multirotor accelerometer reads the
    // thrust axis, not gravity, so the alignment would pull attitude to level.
    bool gravity_tilt_alignment{true};
    double optical_flow_min_quality{0.25};
    double optical_flow_mahalanobis_gate_sq{13.816};
};

struct NavigationDiagnostics {
    NavigationMode mode{NavigationMode::GnssInertial};
    bool gnss_isolated{false};
    bool mag_isolated{false};
    bool imu_shock_active{false};
    bool imu_isolated{false};
    bool backup_imu_active{false};
    double last_gnss_mahalanobis_sq{0.0};
    double last_mag_mahalanobis_sq{0.0};
    double last_flow_mahalanobis_sq{0.0};
    double yaw_variance_rad2{0.05};
    std::uint32_t gnss_rejected_count{0U};
    std::uint32_t mag_rejected_count{0U};
    std::uint32_t imu_shock_count{0U};
    std::uint32_t optical_flow_updates{0U};
    std::uint32_t baro_updates{0U};
};

class NavigationEkf {
public:
    static constexpr std::size_t state_dimension = 6U;

    bool initialize(const NavigationEstimate& initial,
                    const Vector3D& position_variance_m2,
                    const Vector3D& velocity_variance_m2_s2);
    bool configure_survivability(const NavigationSurvivabilityConfig& config);
    bool set_attitude(const Quaternion& attitude_body_to_ned, double yaw_variance_rad2 = 0.05);

    bool predict(const Vector3D& acceleration_ned_m_s2, double dt_seconds,
                 double acceleration_process_noise);
    bool predict_imu(const Vector3D& accel_body_m_s2,
                     const Vector3D& gyro_body_rad_s,
                     double dt_seconds,
                     double acceleration_process_noise,
                     const Vector3D* backup_accel_body_m_s2 = nullptr,
                     const Vector3D* backup_gyro_body_rad_s = nullptr);

    bool update_gnss_position(const Vector3D& position_ned_m,
                              const Vector3D& measurement_variance_m2);
    bool update_magnetometer(const Vector3D& mag_body,
                             const Vector3D& mag_reference_ned,
                             const Vector3D& measurement_variance);
    bool update_magnetometer_heading(double heading_rad, double variance_rad2);
    bool update_optical_flow(double flow_vx_body_m_s,
                             double flow_vy_body_m_s,
                             double agl_height_m,
                             double quality,
                             double velocity_variance_m2_s2);
    bool update_barometric_altitude(double altitude_msl_m,
                                    double measurement_variance_m2);
    bool update_terrain_aided_altitude(double terrain_elevation_m,
                                       double barometric_height_above_terrain_m,
                                       double measurement_variance_m2);

    void reset_gnss_isolation();
    void reset_mag_isolation();

    const NavigationEstimate& estimate() const { return estimate_; }
    const NavigationDiagnostics& diagnostics() const { return diagnostics_; }
    NavigationMode mode() const { return diagnostics_.mode; }
    double covariance(std::size_t row, std::size_t column) const;
    bool initialized() const { return initialized_; }

private:
    bool update_scalar(std::size_t state_index, double measurement,
                       double measurement_variance);
    void refresh_navigation_mode();

    NavigationEstimate estimate_{};
    NavigationSurvivabilityConfig config_{};
    NavigationDiagnostics diagnostics_{};
    std::array<double, state_dimension * state_dimension> covariance_{};
    Vector3D last_nominal_accel_body_{0.0, 0.0, -9.80665};
    Vector3D last_nominal_gyro_body_{0.0, 0.0, 0.0};
    bool has_last_imu_{false};
    std::uint32_t gnss_rejection_streak_{0U};
    std::uint32_t gnss_recovery_streak_{0U};
    std::uint32_t mag_rejection_streak_{0U};
    std::uint32_t imu_recovery_streak_{0U};
    bool optical_flow_active_{false};
    bool initialized_{false};
};

} // namespace CoreAI

#endif
