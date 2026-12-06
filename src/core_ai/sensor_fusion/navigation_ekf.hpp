#ifndef CORE_AI_SENSOR_FUSION_NAVIGATION_EKF_HPP
#define CORE_AI_SENSOR_FUSION_NAVIGATION_EKF_HPP

#include "core_ai/flight_dynamics/six_dof.hpp"
#include <array>
#include <cstddef>

namespace CoreAI {

struct NavigationEstimate {
    Vector3D position_ned_m{};
    Vector3D velocity_ned_m_s{};
};

class NavigationEkf {
public:
    static constexpr std::size_t state_dimension = 6U;

    bool initialize(const NavigationEstimate& initial,
                    const Vector3D& position_variance_m2,
                    const Vector3D& velocity_variance_m2_s2);
    bool predict(const Vector3D& acceleration_ned_m_s2, double dt_seconds,
                 double acceleration_process_noise);
    bool update_gnss_position(const Vector3D& position_ned_m,
                              const Vector3D& measurement_variance_m2);
    bool update_barometric_altitude(double altitude_msl_m,
                                    double measurement_variance_m2);
    bool update_terrain_aided_altitude(double terrain_elevation_m,
                                       double barometric_height_above_terrain_m,
                                       double measurement_variance_m2);

    const NavigationEstimate& estimate() const { return estimate_; }
    double covariance(std::size_t row, std::size_t column) const;
    bool initialized() const { return initialized_; }

private:
    bool update_scalar(std::size_t state_index, double measurement,
                       double measurement_variance);
    NavigationEstimate estimate_{};
    std::array<double, state_dimension * state_dimension> covariance_{};
    bool initialized_{false};
};

} // namespace CoreAI

#endif
