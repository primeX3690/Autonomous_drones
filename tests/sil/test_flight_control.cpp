#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/flight_dynamics/control_allocation.hpp"
#include "platform/realtime_timer.hpp"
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

    {  // Regression: with no forces, yawing the body must not turn the velocity vector.
        CoreAI::SixDOFSimulator spin;
        spin.init();
        CoreAI::SimulationParameters sp{};
        sp.gravity_ned_m_s2 = {0.0, 0.0, 0.0};
        assert(spin.configure(sp));
        CoreAI::AircraftState a{};
        a.velocity_body_m_s = {100.0, 0.0, 0.0};
        a.angular_rates_body_rad_s = {0.0, 0.0, 1.0};
        assert(spin.set_state(a));
        for (int i = 0; i < 1000; ++i) assert(spin.update_dynamics({}, {}, 0.001));
        const auto end = spin.get_state();  // 1 s: north ~100 m, east ~0 m
        assert(std::abs(end.position_ned_m.x - 100.0) < 0.1);
        assert(std::abs(end.position_ned_m.y) < 0.1);
    }

    // WPCA Battle-Damage ControlMixer verification (Quad-X & Hexa-X).
    CoreAI::ControlMixer quad_mixer;
    assert(quad_mixer.configure_quad_x(0.25, 20.0, 1.5));
    CoreAI::MixerAllocationResult mix_res;
    const CoreAI::VirtualControlCommand hover_cmd{0.5, -0.4, 0.3, 40.0};
    assert(quad_mixer.allocate(hover_cmd, mix_res));
    assert(mix_res.valid && mix_res.healthy_actuator_count == 4U);
    assert(!mix_res.yaw_authority_shed && mix_res.roll_pitch_preserved);
    assert(std::abs(mix_res.achieved_control.roll_moment_nm - hover_cmd.roll_moment_nm) < 1e-4);
    assert(std::abs(mix_res.achieved_control.pitch_moment_nm - hover_cmd.pitch_moment_nm) < 1e-4);
    assert(std::abs(mix_res.achieved_control.yaw_moment_nm - hover_cmd.yaw_moment_nm) < 1e-4);
    assert(std::abs(mix_res.achieved_control.collective_thrust_n - hover_cmd.collective_thrust_n) < 1e-4);

    // Flak hit / ESC burnout on Motor 0 (Front-Right): must preserve roll/pitch/thrust
    // within 1 control cycle (< 200 us) with zero allocations and shed yaw gracefully.
    assert(quad_mixer.set_actuator_health(0U, 0.0));
    const CoreAI::VirtualControlCommand damaged_cmd{0.2, -0.2, 0.5, 24.0};
    {
        Platform::RealtimeAllocationGuard alloc_guard;
        const std::uint64_t t0 = Platform::MonotonicLoopTimer::monotonic_now_ns();
        assert(quad_mixer.allocate(damaged_cmd, mix_res));
        const std::uint64_t elapsed_ns = Platform::MonotonicLoopTimer::monotonic_now_ns() - t0;
        assert(!alloc_guard.violated());
        assert(elapsed_ns < 200000ULL);
    }
    assert(mix_res.valid && mix_res.healthy_actuator_count == 3U);
    assert(mix_res.commands[0] == 0.0);
    assert(mix_res.yaw_authority_shed);
    assert(mix_res.roll_pitch_preserved);
    assert(std::abs(mix_res.achieved_control.roll_moment_nm - damaged_cmd.roll_moment_nm) < 1e-3);
    assert(std::abs(mix_res.achieved_control.pitch_moment_nm - damaged_cmd.pitch_moment_nm) < 1e-3);
    assert(std::abs(mix_res.achieved_control.collective_thrust_n - damaged_cmd.collective_thrust_n) < 1e-3);

    // Hexa-X with 1 motor destroyed preserves all 4 axes (roll, pitch, yaw, thrust).
    CoreAI::ControlMixer hexa_mixer;
    assert(hexa_mixer.configure_hexa_x(0.35, 18.0, 1.2));
    assert(hexa_mixer.set_actuator_health(2U, 0.0));
    const CoreAI::VirtualControlCommand hexa_cmd{0.6, 0.5, -0.3, 45.0};
    assert(hexa_mixer.allocate(hexa_cmd, mix_res));
    assert(mix_res.valid && mix_res.commands[2] == 0.0);
    assert(mix_res.roll_pitch_preserved);
    assert(std::abs(mix_res.achieved_control.roll_moment_nm - hexa_cmd.roll_moment_nm) < 1e-2);
    assert(std::abs(mix_res.achieved_control.pitch_moment_nm - hexa_cmd.pitch_moment_nm) < 1e-2);
    assert(std::abs(mix_res.achieved_control.yaw_moment_nm - hexa_cmd.yaw_moment_nm) < 1e-2);
    assert(std::abs(mix_res.achieved_control.collective_thrust_n - hexa_cmd.collective_thrust_n) < 1e-2);
    return 0;
}
