#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/flight_dynamics/control_allocation.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace {
CoreAI::EulerAngles euler(const CoreAI::Quaternion& q) {
    const double roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z),
                                   1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    const double pitch_term = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    const double pitch = std::asin(pitch_term);
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return {roll, pitch, yaw};
}
}

int main() {
    CoreAI::ControlAllocation allocator;
    CoreAI::SurfaceControlCommands surfaces;
    const CoreAI::Vector3D authority{10.0, 10.0, 5.0};
    assert(allocator.allocate_surfaces({5.0, 3.0, -2.0}, authority, 0.4, surfaces));
    const auto reconstructed = allocator.reconstruct_virtual_moment(surfaces, authority);
    assert(std::abs(reconstructed.x - 5.0) < 1e-12);
    assert(std::abs(reconstructed.y - 3.0) < 1e-12);
    assert(std::abs(reconstructed.z + 2.0) < 1e-12);
    assert(!allocator.allocate_surfaces({1.0, 2.0, 3.0}, {}, 0.5, surfaces));
    assert(surfaces.left_elevon == 0.0);

    CoreAI::VirtualLqrController lqr;
    std::array<double, 18> gains{
        100.0, 0.0, 0.0, 10.0, 0.0, 0.0,
        0.0, 100.0, 0.0, 0.0, 10.0, 0.0,
        0.0, 0.0, 50.0, 0.0, 0.0, 8.0
    };
    assert(lqr.configure(gains, 40.0));
    CoreAI::Vector3D lqr_command{};
    assert(lqr.update({}, {0.1, 0.0, 0.0}, {0.1, 0.0, 0.0}, lqr_command));
    assert(lqr_command.x < 0.0);

    CoreAI::VirtualPidController pid;
    const CoreAI::PidGains roll_gains{80.0, 1.0, 35.0};
    const CoreAI::PidGains other_gains{40.0, 0.5, 20.0};
    assert(pid.configure(roll_gains, other_gains, other_gains, 50.0, 0.25));
    CoreAI::SimulationParameters parameters;
    parameters.mass_kg = 25.0;
    parameters.inertia = {10.0, 12.0, 14.0, 0.0};
    parameters.reference_area_m2 = 1.0;
    parameters.zero_lift_drag_coefficient = 0.04;
    parameters.lift_curve_slope_per_rad = 3.0;
    parameters.reference_span_m = 2.0;
    parameters.reference_chord_m = 1.0;
    parameters.roll_moment_coefficient_per_rad = -0.05;
    parameters.pitch_moment_coefficient_per_rad = -0.1;
    parameters.yaw_moment_coefficient_per_rad = 0.05;
    CoreAI::SixDOFSimulator simulator;
    simulator.init();
    assert(simulator.configure(parameters));
    CoreAI::AircraftState initial;
    initial.attitude_body_to_ned = {std::cos(0.075), std::sin(0.075), 0.0, 0.0};
    initial.velocity_body_m_s = {20.0, 0.0, 0.0};
    assert(simulator.set_state(initial));
    assert(simulator.set_wind_velocity_ned_m_s({0.0, 3.0, 0.0}));

    constexpr double dt = 0.01;
    for (int step = 0; step < 1000; ++step) {
        const double crosswind_m_s = step >= 100 && step < 150 ? 9.0 : 3.0;
        assert(simulator.set_wind_velocity_ned_m_s({0.0, crosswind_m_s, 0.0}));
        CoreAI::Vector3D command{};
        assert(pid.update({}, euler(simulator.get_state().attitude_body_to_ned),
                          simulator.get_state().angular_rates_body_rad_s, dt, command));
        CoreAI::SurfaceControlCommands virtual_surfaces{};
        assert(allocator.allocate_surfaces(command, {50.0, 50.0, 50.0}, 0.5,
                                            virtual_surfaces));
        const auto allocated_moment = allocator.reconstruct_virtual_moment(
            virtual_surfaces, {50.0, 50.0, 50.0});
        assert(simulator.update_dynamics({}, allocated_moment, dt));
    }
    const auto final_attitude = euler(simulator.get_state().attitude_body_to_ned);
    assert(std::abs(final_attitude.roll_rad) < 0.03);
    assert(std::abs(simulator.get_state().angular_rates_body_rad_s.x) < 0.05);
    assert(simulator.get_state().velocity_body_m_s.y > 0.0);
    assert(!simulator.set_wind_velocity_ned_m_s(
        {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}));
    return 0;
}
