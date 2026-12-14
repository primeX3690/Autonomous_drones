#ifndef CORE_AI_AIRFRAME_PROFILE_HPP
#define CORE_AI_AIRFRAME_PROFILE_HPP
// Selectable airframe data for simulation. Research values, not flight data.
#include <cstddef>
#include <string_view>

namespace CoreAI {
enum class Airframe { QuadX25kg, CargoFixedWing1500kg };

struct AirframeProfile {
    const char* name;
    double mass_kg, ixx, iyy, izz;          // kg, kg m^2
    double span_m, wing_area_m2;            // 0 for multirotor
    double cruise_min_m_s, cruise_max_m_s;  // true airspeed
    double actuator_lag_s, engine_lag_s;
    std::size_t actuator_count;
};

inline constexpr AirframeProfile airframe_profile(Airframe a) noexcept {
    if (a == Airframe::CargoFixedWing1500kg) {
        return {"cargo-fixed-wing-1500kg", 1500.0, 2850.0, 6400.0, 8900.0, 11.5, 18.5,
                180.0, 220.0, 0.035, 0.35, 6U};
    }
    return {"quad-x-25kg", 25.0, 1.2, 1.2, 2.2, 0.0, 0.0, 0.0, 20.0, 0.015, 0.015, 4U};
}

inline constexpr bool parse_airframe(std::string_view s, Airframe& out) noexcept {
    if (s == "quad") { out = Airframe::QuadX25kg; return true; }
    if (s == "fixed-wing") { out = Airframe::CargoFixedWing1500kg; return true; }
    return false;
}
}  // namespace CoreAI
#endif
