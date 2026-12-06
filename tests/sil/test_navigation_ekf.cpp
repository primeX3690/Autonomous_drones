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
    return 0;
}
