#ifndef CONFIG_HPP
#define CONFIG_HPP
#include <cstdint>
namespace AvionicsConfig {
constexpr std::uint32_t CONTROL_LOOP_FREQ_HZ = 1000;
constexpr double LOOP_PERIOD_S = 1.0 / CONTROL_LOOP_FREQ_HZ;
constexpr double GRAVITY_M_S2 = 9.80665;
constexpr double MAX_SIMULATION_STEP_S = 0.02;
constexpr std::uint32_t EDGE_CASE_COUNT = 34;
constexpr std::uint32_t FAIL_SAFE_COUNT = 15;
}
#endif
