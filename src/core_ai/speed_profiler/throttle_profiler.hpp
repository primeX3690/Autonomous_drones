#ifndef THROTTLE_PROFILER_HPP
#define THROTTLE_PROFILER_HPP
namespace CoreAI {
enum class FlightMode { GROUND_TEST, CRUISE_SIMULATION, ENERGY_LIMITED_SIMULATION };
class SpeedThrottleProfiler {
public: void init(); bool update_throttle_profile(FlightMode mode,double speed_m_s,double energy_fraction,double& output_fraction);
private: double profile_{0.0};
};
}
#endif
