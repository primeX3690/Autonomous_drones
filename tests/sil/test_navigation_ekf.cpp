#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/sensor_fusion/navigation_ekf.hpp"
#include "core_ai/sensor_fusion/tercom_eval.hpp"
#include <cassert>
#include <cmath>
#include <limits>

int main() {
    CoreAI::NavigationEkf ekf;
    const CoreAI::NavigationEstimate initial{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
    assert(ekf.initialize(initial, {10.0, 10.0, 10.0}, {1.0, 1.0, 1.0}));
    const double initial_north_variance = ekf.covariance(0U, 0U);
    assert(ekf.predict({0.0, 0.0, 0.0}, 1.0, 0.1));
    assert(std::abs(ekf.estimate().position_ned_m.x - 1.0) < 1e-12);
    assert(ekf.covariance(0U, 0U) > initial_north_variance);

    assert(ekf.update_gnss_position({0.8, 0.0, 0.0}, {0.25, 0.25, 0.25}));
    assert(ekf.estimate().position_ned_m.x < 1.0);
    assert(ekf.covariance(0U, 0U) < initial_north_variance + 1.1);
    const auto before_bad_fix = ekf.estimate();
    assert(!ekf.update_gnss_position({2.0, 3.0, 4.0},
        {0.2, std::numeric_limits<double>::quiet_NaN(), 0.2}));
    assert(ekf.estimate().position_ned_m.x == before_bad_fix.position_ned_m.x);

    assert(ekf.update_terrain_aided_altitude(150.0, 60.0, 4.0));
    assert(ekf.estimate().position_ned_m.z < 0.0);
    assert(ekf.covariance(2U, 2U) < initial_north_variance);
    assert(!ekf.update_terrain_aided_altitude(150.0, -1.0, 4.0));
    assert(!ekf.predict({}, 0.0, 0.1));
    assert(std::isnan(ekf.covariance(6U, 0U)));

    const float measured_profile[]{101.0F, 103.0F, 101.0F, 99.0F};
    const float matching_profile[]{1.0F, 3.0F, 1.0F, -1.0F};
    const float mismatching_profile[]{1.0F, 1.0F, 3.0F, 5.0F};
    const CoreAI::TerrainCandidate candidates[]{
        {100.0, 200.0, mismatching_profile, 4U},
        {500.0, 600.0, matching_profile, 4U}
    };
    CoreAI::TercomEvaluator tercom;
    CoreAI::TerrainMatch match;
    assert(tercom.match_profile(measured_profile, 4U, candidates, 2U, match));
    assert(match.valid && match.candidate_index == 1U);
    assert(match.east_m == 500.0 && match.north_m == 600.0);
    assert(match.profile_rmse_m < 1e-6);
    assert(!tercom.match_profile(nullptr, 4U, candidates, 2U, match));
    assert(!match.valid);

    // Survivability tests: GNSS spoofing Mahalanobis gating + optical flow/baro fallback.
    CoreAI::NavigationEkf nav;
    assert(nav.initialize({{10.0, 5.0, -50.0}, {2.0, 0.0, 0.0}},
                          {1.0, 1.0, 1.0}, {0.25, 0.25, 0.25}));
    // Sudden 200m GNSS spoof jump must be gated out & isolate GNSS.
    assert(!nav.update_gnss_position({210.0, 5.0, -50.0}, {1.0, 1.0, 1.0}));
    assert(nav.diagnostics().gnss_rejected_count == 1U);
    assert(nav.diagnostics().gnss_isolated);
    assert(nav.diagnostics().last_gnss_mahalanobis_sq > 16.266);
    assert(std::abs(nav.estimate().position_ned_m.x - 10.0) < 1e-9);
    assert(nav.mode() == CoreAI::NavigationMode::BaroInertialFallback);

    // Engage optical flow + barometric fallback while GNSS is isolated.
    assert(nav.update_optical_flow(2.1, -0.05, 50.0, 0.9, 0.1));
    assert(nav.update_barometric_altitude(50.2, 0.5));
    assert(nav.mode() == CoreAI::NavigationMode::OpticalFlowBaroInertial);
    assert(nav.diagnostics().optical_flow_updates == 1U);
    assert(nav.diagnostics().baro_updates == 1U);

    // Magnetometer Mahalanobis & EMP norm anomaly gating.
    const CoreAI::Vector3D mag_ref{0.35, 0.02, 0.42};
    assert(nav.update_magnetometer(mag_ref, mag_ref, {0.01, 0.01, 0.01}));
    assert(!nav.diagnostics().mag_isolated);
    // Inject strong magnetic interference / spoof spike (3x norm + rotated).
    assert(!nav.update_magnetometer({-1.5, 1.8, 0.1}, mag_ref, {0.01, 0.01, 0.01}));
    assert(!nav.update_magnetometer({-1.5, 1.8, 0.1}, mag_ref, {0.01, 0.01, 0.01}));
    assert(!nav.update_magnetometer({-1.5, 1.8, 0.1}, mag_ref, {0.01, 0.01, 0.01}));
    assert(nav.diagnostics().mag_isolated);
    assert(nav.diagnostics().mag_rejected_count == 3U);

    // IMU high-G blast shockwave isolation without crashing attitude estimator.
    assert(nav.predict_imu({0.0, 0.0, -9.80665}, {0.0, 0.0, 0.0}, 0.002, 0.1));
    assert(!nav.diagnostics().imu_shock_active);
    const auto pre_shock_q = nav.estimate().attitude_body_to_ned;
    // Inject 18G blast shockwave on primary IMU (no backup): must isolate & coast safely.
    assert(nav.predict_imu({150.0, -95.0, 40.0}, {0.0, 0.0, 0.0}, 0.002, 0.1));
    assert(nav.diagnostics().imu_shock_active);
    assert(nav.diagnostics().imu_isolated);
    assert(nav.mode() == CoreAI::NavigationMode::ShockCoast);
    const auto post_shock_q = nav.estimate().attitude_body_to_ned;
    const double q_norm = std::sqrt(post_shock_q.w * post_shock_q.w + post_shock_q.x * post_shock_q.x +
                                    post_shock_q.y * post_shock_q.y + post_shock_q.z * post_shock_q.z);
    assert(std::abs(q_norm - 1.0) < 1e-9);
    assert(std::abs(post_shock_q.w - pre_shock_q.w) < 1e-4);

    // Failover to healthy backup IMU when primary is hit by shockwave.
    const CoreAI::Vector3D clean_acc{0.0, 0.0, -9.80665};
    const CoreAI::Vector3D clean_gyro{0.0, 0.0, 0.0};
    assert(nav.predict_imu({180.0, 50.0, -90.0}, {0.0, 0.0, 0.0}, 0.002, 0.1,
                           &clean_acc, &clean_gyro));
    assert(nav.diagnostics().backup_imu_active);
    assert(!nav.diagnostics().imu_shock_active);
    return 0;
}
