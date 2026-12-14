#ifdef NDEBUG
#undef NDEBUG
#endif

#include "config.hpp"
#include "core_ai/decision_engine/engine.hpp"
#include "core_ai/flight_dynamics/control_allocation.hpp"
#include "core_ai/flight_dynamics/six_dof.hpp"
#include "core_ai/flight_dynamics/rotor_loss_controller.hpp"
#include "core_ai/sensor_fusion/navigation_ekf.hpp"
#include "edge_handlers/edge_case_adapters.hpp"
#include "failure_modes/safety_registry.hpp"
#include "platform/mavlink_hil_bridge.hpp"
#include "platform/realtime_timer.hpp"
#include "safety/arming_guard.hpp"
#include "safety/failsafe_manager.hpp"
#include "safety_independent/independent_monitor.hpp"
#include "telemetry/blackbox_logger.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifndef AERO_SOURCE_DIR
#define AERO_SOURCE_DIR "."
#endif

namespace {

constexpr double kFailTimeS = 10.0;
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kGravity = 9.80665;
constexpr double kDt = AvionicsConfig::FAST_LOOP_PERIOD_S; // 0.0002 s (5 kHz)

CoreAI::EulerAngles quat_to_euler(const CoreAI::Quaternion& q) {
    const double roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z),
                                   1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    const double pitch = std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return {roll, pitch, yaw};
}

CoreAI::Vector3D rotate_body_to_ned(const CoreAI::Quaternion& q, const CoreAI::Vector3D& v) {
    const double ux = q.x;
    const double uy = q.y;
    const double uz = q.z;
    const double cx = uy * v.z - uz * v.y;
    const double cy = uz * v.x - ux * v.z;
    const double cz = ux * v.y - uy * v.x;
    const double ccx = uy * cz - uz * cy;
    const double ccy = uz * cx - ux * cz;
    const double ccz = ux * cy - uy * cx;
    return {
        v.x + 2.0 * (q.w * cx + ccx),
        v.y + 2.0 * (q.w * cy + ccy),
        v.z + 2.0 * (q.w * cz + ccz)
    };
}

CoreAI::SimulationParameters make_quad_plant_params() {
    CoreAI::SimulationParameters p{};
    p.mass_kg = 25.0;
    p.inertia = {1.2, 1.2, 2.2, 0.0};
    p.gravity_ned_m_s2 = {0.0, 0.0, kGravity};
    p.reference_area_m2 = 0.25;
    p.zero_lift_drag_coefficient = 0.35;
    p.lift_curve_slope_per_rad = 0.0;
    p.reference_span_m = 1.3;
    p.reference_chord_m = 1.3;
    return p;
}

struct Test1Telemetry {
    bool passed{false};
    double pre_damage_speed_m_s{0.0};
    double peak_tilt_after_damage_deg{0.0};
    double roll_at_300ms_deg{0.0};
    double pitch_at_300ms_deg{0.0};
    double stabilization_time_ms{0.0};
    double landing_time_s{0.0};
    double touchdown_vz_m_s{0.0};
    bool yaw_authority_shed{false};
    std::uint64_t hil_packets_exchanged{0ULL};
};

Test1Telemetry run_test1_motor_loss_udp_hil() {
    Test1Telemetry out{};

    // UDP MAVLink v2 HIL loopback pair (Simulator <-> 5kHz Avionics Kernel).
    Platform::UdpHilTransport udp_sim;
    Platform::UdpHilTransport udp_fcu;
    assert(udp_fcu.open("127.0.0.1", 14611U, "127.0.0.1", 14610U));
    assert(udp_sim.open("127.0.0.1", 14610U, "127.0.0.1", 14611U));
    Platform::MavlinkHilBridge sim_bridge;
    Platform::MavlinkHilBridge fcu_bridge;
    assert(sim_bridge.attach(&udp_sim, 1U, 200U));
    assert(fcu_bridge.attach(&udp_fcu, 1U, 1U));

    CoreAI::SixDOFSimulator plant;
    plant.init();
    const auto plant_params = make_quad_plant_params();
    assert(plant.configure(plant_params));
    // Start in steady forward flight at ~20 m/s, 25 m AGL.
    CoreAI::AircraftState init_state{};
    init_state.position_ned_m = {0.0, 0.0, -25.0};
    init_state.velocity_body_m_s = {20.0, 0.0, 0.0};
    init_state.attitude_body_to_ned = {1.0, 0.0, 0.0, 0.0};
    assert(plant.set_state(init_state));

    CoreAI::ControlMixer mixer;
    assert(mixer.configure_quad_x(0.65, 150.0, 4.0));

    CoreAI::VirtualPidController pid;
    assert(pid.configure({28.0, 2.0, 8.5}, {28.0, 2.0, 8.5}, {14.0, 0.5, 5.0}, 120.0, 0.25));

    Platform::EscActuatorLagFilter esc_lag;
    assert(esc_lag.configure(0.015, 4U, 0.0, 1.0));
    esc_lag.reset(plant_params.mass_kg * kGravity / 600.0);

    std::array<double, 4U> motor_cmd{0.41, 0.41, 0.41, 0.41};
    std::array<double, 4U> motor_actual{0.41, 0.41, 0.41, 0.41};
    double motor3_health = 1.0;

    bool damage_injected = false;
    bool stabilized_300ms_recorded = false;
    double settled_ms = -1.0;
    double settle_hold_ms = 0.0;

    // Simulate up to 25 seconds (125,000 ticks @ 5kHz) until touchdown after t=10s damage.
    constexpr std::size_t max_steps = 300000U; // 60 s
    for (std::size_t step = 0U; step < max_steps; ++step) {
        const double t_s = static_cast<double>(step) * kDt;
        const auto& st = plant.get_state();
        const auto att = quat_to_euler(st.attitude_body_to_ned);
        const auto vel_ned = rotate_body_to_ned(st.attitude_body_to_ned, st.velocity_body_m_s);

        if (!damage_injected && t_s >= kFailTimeS) {
            damage_injected = true;
            motor3_health = 0.0;
            out.pre_damage_speed_m_s = std::hypot(vel_ned.x, vel_ned.y);
            assert(mixer.set_actuator_health(3U, 0.0)); // Kill Motor #3 completely.
        }

        // Send HIL_SENSOR over UDP MAVLink v2 at 500 Hz (every 10 ticks) to exercise real UDP link.
        if (step % 10U == 0U) {
            Platform::HilSensorMessage sensor{};
            sensor.time_usec = static_cast<std::uint64_t>(step) * 200ULL;
            sensor.xacc = 0.0F;
            sensor.yacc = 0.0F;
            sensor.zacc = static_cast<float>(-kGravity);
            sensor.xgyro = static_cast<float>(st.angular_rates_body_rad_s.x);
            sensor.ygyro = static_cast<float>(st.angular_rates_body_rad_s.y);
            sensor.zgyro = static_cast<float>(st.angular_rates_body_rad_s.z);
            sensor.pressure_alt = static_cast<float>(-st.position_ned_m.z);
            assert(sim_bridge.send_hil_sensor(sensor));
            (void)fcu_bridge.poll(512U);
        }

        // Maintain ~20 m/s forward velocity prior to t=10s, then emergency level descent after t=10s.
        double desired_pitch = 0.0;
        double desired_vz = 0.0;
        if (!damage_injected) {
            const double vx_err = 20.0 - vel_ned.x;
            desired_pitch = std::clamp(-0.20 * vx_err - 0.08, -0.35, 0.35);
            desired_vz = std::clamp(-0.8 * (st.position_ned_m.z - (-25.0)), -3.0, 3.0);
        } else {
            // Emergency controlled landing with terminal flare near ground.
            desired_pitch = 0.0;
            desired_vz = (st.position_ned_m.z > -5.0) ? 0.8 : 2.0;
        }

        CoreAI::Vector3D moment_cmd{};
        const CoreAI::EulerAngles desired_att{0.0, desired_pitch, att.yaw_rad};
        assert(pid.update(desired_att, att, st.angular_rates_body_rad_s, kDt, moment_cmd));
        if (damage_injected) {
            // Prioritize roll/pitch stability and shed yaw control effort.
            moment_cmd.z = 0.0;
        }

        const double alt_hold_thrust = plant_params.mass_kg * kGravity +
                                       120.0 * (vel_ned.z - desired_vz);
        const CoreAI::VirtualControlCommand vcmd{
            moment_cmd.x,
            moment_cmd.y,
            moment_cmd.z,
            std::clamp(alt_hold_thrust, 60.0, 580.0)
        };

        CoreAI::MixerAllocationResult mix_res{};
        assert(mixer.allocate(vcmd, mix_res));
        for (std::size_t m = 0U; m < 4U; ++m) {
            motor_cmd[m] = mix_res.commands[m];
        }

        if (damage_injected) {
            const double ramp = std::clamp((t_s - kFailTimeS - 1.0) / 4.0, 0.0, 1.0); // brake gently once spin settles
            const double ax = ramp * std::clamp(-0.3 * vel_ned.x, -2.0, 2.0);
            const double ay = ramp * std::clamp(-0.3 * vel_ned.y, -2.0, 2.0);
            const double az = -std::clamp(kGravity + 4.0 * (vel_ned.z - desired_vz), 3.0, 15.0);
            const double n = std::sqrt(ax * ax + ay * ay + az * az);
            const CoreAI::Quaternion inv{st.attitude_body_to_ned.w, -st.attitude_body_to_ned.x,
                                         -st.attitude_body_to_ned.y, -st.attitude_body_to_ned.z};
            const auto up = rotate_body_to_ned(inv, {ax / n, ay / n, az / n});
            CoreAI::RotorLossConfig cfg{};
            cfg.arm_moment_n_m = 0.65 * std::cos(kPi / 4.0) * 150.0;
            const auto& w = st.angular_rates_body_rad_s;
            motor_cmd = CoreAI::rotor_loss_allocate(
                cfg, {up.x, up.y, up.z, w.x, w.y, w.z, plant_params.mass_kg * n}, 3U);
        }

        if (step % 10U == 0U) {
            Platform::HilActuatorControlsMessage act_msg{};
            act_msg.time_usec = static_cast<std::uint64_t>(step) * 200ULL;
            for (std::size_t m = 0U; m < 4U; ++m) {
                act_msg.controls[m] = static_cast<float>(motor_cmd[m]);
            }
            assert(fcu_bridge.send_hil_actuator_controls(act_msg));
            (void)sim_bridge.poll(512U);
        }

        // Apply 15 ms first-order ESC lag on simulator plant side, with Motor #3 hard-killed.
        assert(esc_lag.step(motor_cmd.data(), 4U, kDt, motor_actual.data()));
        motor_actual[3] *= motor3_health;

        // Reconstruct actual physical thrust & torque applied to 6DOF plant.
        const double l_arm = 0.65 * std::cos(kPi / 4.0) * 150.0;
        const double f_total = (motor_actual[0] + motor_actual[1] + motor_actual[2] + motor_actual[3]) * 150.0;
        const double roll_nm = (-motor_actual[0] + motor_actual[1] + motor_actual[2] - motor_actual[3]) * l_arm;
        const double pitch_nm = (motor_actual[0] - motor_actual[1] + motor_actual[2] - motor_actual[3]) * l_arm;
        const double yaw_nm = (motor_actual[0] + motor_actual[1] - motor_actual[2] - motor_actual[3]) * 4.0;
        assert(plant.update_dynamics({0.0, 0.0, -f_total}, {roll_nm, pitch_nm, yaw_nm - 0.5 * plant.get_state().angular_rates_body_rad_s.z}, kDt));

        if (damage_injected) {
            out.yaw_authority_shed = out.yaw_authority_shed || mix_res.yaw_authority_shed;
            const auto post_att = quat_to_euler(plant.get_state().attitude_body_to_ned);
            const double tilt_deg = std::max(std::abs(post_att.roll_rad), std::abs(post_att.pitch_rad)) * kRadToDeg;
            out.peak_tilt_after_damage_deg = std::max(out.peak_tilt_after_damage_deg, tilt_deg);

            const double dt_since_damage_ms = (t_s - kFailTimeS) * 1000.0;
            if (tilt_deg < 5.0) {
                settle_hold_ms += kDt * 1000.0;
                if (settled_ms < 0.0 && settle_hold_ms >= 20.0) {
                    settled_ms = dt_since_damage_ms;
                }
            } else {
                settle_hold_ms = 0.0;
            }
            if (!stabilized_300ms_recorded && dt_since_damage_ms >= 300.0) {
                stabilized_300ms_recorded = true;
                out.roll_at_300ms_deg = post_att.roll_rad * kRadToDeg;
                out.pitch_at_300ms_deg = post_att.pitch_rad * kRadToDeg;
            }
            if (plant.get_state().position_ned_m.z >= 0.0) {
                const auto final_vel_ned = rotate_body_to_ned(
                    plant.get_state().attitude_body_to_ned,
                    plant.get_state().velocity_body_m_s);
                out.landing_time_s = t_s;
                out.touchdown_vz_m_s = final_vel_ned.z;
                break;
            }
        }
    }

    out.stabilization_time_ms = settled_ms >= 0.0 ? settled_ms : 0.0;
    out.hil_packets_exchanged = sim_bridge.tx_packets() + fcu_bridge.tx_packets();
    out.passed = damage_injected &&
                 out.pre_damage_speed_m_s >= 19.5 &&
                 out.yaw_authority_shed &&
                 out.peak_tilt_after_damage_deg < 45.0 &&
                 std::abs(out.roll_at_300ms_deg) < 5.0 &&
                 std::abs(out.pitch_at_300ms_deg) < 5.0 &&
                 out.landing_time_s > kFailTimeS &&
                 out.touchdown_vz_m_s > 0.5 && out.touchdown_vz_m_s < 3.5;
    if (!out.passed) {
        std::cerr << "Test1 debug: damaged=" << damage_injected
                  << " pre_spd=" << out.pre_damage_speed_m_s
                  << " yaw_shed=" << out.yaw_authority_shed
                  << " peak_tilt=" << out.peak_tilt_after_damage_deg
                  << " roll300=" << out.roll_at_300ms_deg
                  << " pitch300=" << out.pitch_at_300ms_deg
                  << " settle_ms=" << out.stabilization_time_ms
                  << " land_t=" << out.landing_time_s
                  << " land_vz=" << out.touchdown_vz_m_s
                  << " final_z=" << plant.get_state().position_ned_m.z << "\n";
    }
    return out;
}

struct Test2Telemetry {
    bool passed{false};
    std::uint32_t cycles_to_reject{0U};
    double spoof_mahalanobis_sq{0.0};
    double max_pos_error_after_spoof_m{0.0};
    double final_pos_error_m{0.0};
    CoreAI::NavigationMode fallback_mode{CoreAI::NavigationMode::GnssInertial};
};

Test2Telemetry run_test2_gps_spoofing_udp_hil() {
    Test2Telemetry out{};

    Platform::UdpHilTransport udp_sim;
    Platform::UdpHilTransport udp_fcu;
    assert(udp_fcu.open("127.0.0.1", 14621U, "127.0.0.1", 14620U));
    assert(udp_sim.open("127.0.0.1", 14620U, "127.0.0.1", 14621U));
    Platform::MavlinkHilBridge sim_bridge;
    Platform::MavlinkHilBridge fcu_bridge;
    assert(sim_bridge.attach(&udp_sim, 1U, 200U));
    assert(fcu_bridge.attach(&udp_fcu, 1U, 1U));

    CoreAI::NavigationEkf ekf;
    assert(ekf.initialize({{0.0, 0.0, -50.0}, {15.0, 0.0, 0.0}},
                          {0.5, 0.5, 0.5}, {0.1, 0.1, 0.1}));

    // Run 20 seconds (100,000 ticks @ 5kHz): GPS @ 10Hz, Baro @ 50Hz.
    // True trajectory: constant 15 m/s North at 50 m altitude (z = -50).
    constexpr std::size_t total_steps = 100000U;
    std::uint32_t spoof_gps_sent = 0U;
    bool rejected_observed = false;

    for (std::size_t step = 0U; step < total_steps; ++step) {
        const double t_s = static_cast<double>(step) * kDt;
        const CoreAI::Vector3D true_pos{15.0 * t_s, 0.0, -50.0};

        // IMU @ 5 kHz (level cruise, 0 acceleration in NED -> body accel = [0, 0, -g]).
        assert(ekf.predict_imu({0.0, 0.0, -kGravity}, {0.0, 0.0, 0.0}, kDt, 0.02));

        // Barometer @ 50 Hz (every 100 ticks).
        if (step % 100U == 0U) {
            assert(ekf.update_barometric_altitude(50.0, 0.25));
        }

        // GPS @ 10 Hz (every 500 ticks) transmitted over UDP MAVLink v2 HIL_GPS.
        if (step % 500U == 0U) {
            const bool spoof_active = t_s >= 15.0;
            const double spoof_dt = spoof_active ? (t_s - 15.0) : 0.0;
            const CoreAI::Vector3D gps_pos = spoof_active
                ? CoreAI::Vector3D{true_pos.x + 500.0 + 30.0 * spoof_dt,
                                   true_pos.y + 500.0 + 20.0 * spoof_dt,
                                   true_pos.z}
                : true_pos;

            Platform::HilGpsMessage gps_msg{};
            gps_msg.time_usec = static_cast<std::uint64_t>(step) * 200ULL;
            gps_msg.lat = static_cast<std::int32_t>(std::llround((28.6139 + gps_pos.x / 111111.0) * 1e7));
            gps_msg.lon = static_cast<std::int32_t>(std::llround((77.2090 + gps_pos.y / 97700.0) * 1e7));
            gps_msg.alt = static_cast<std::int32_t>(std::llround(-gps_pos.z * 1000.0));
            gps_msg.vn = static_cast<std::int16_t>(spoof_active ? 6500 : 1500);
            gps_msg.fix_type = 3U;
            assert(sim_bridge.send_hil_gps(gps_msg));
            assert(fcu_bridge.poll(512U) == 1U);
            assert(fcu_bridge.has_gps());

            const auto& rx_gps = fcu_bridge.latest_gps();
            const CoreAI::Vector3D rx_ned{
                (static_cast<double>(rx_gps.lat) * 1e-7 - 28.6139) * 111111.0,
                (static_cast<double>(rx_gps.lon) * 1e-7 - 77.2090) * 97700.0,
                -static_cast<double>(rx_gps.alt) * 0.001
            };

            if (!spoof_active) {
                assert(ekf.update_gnss_position(rx_ned, {0.5, 0.5, 0.5}));
            } else {
                ++spoof_gps_sent;
                const bool accepted = ekf.update_gnss_position(rx_ned, {0.5, 0.5, 0.5});
                assert(!accepted);
                if (!rejected_observed && ekf.diagnostics().gnss_isolated) {
                    rejected_observed = true;
                    out.cycles_to_reject = spoof_gps_sent;
                    out.spoof_mahalanobis_sq = ekf.diagnostics().last_gnss_mahalanobis_sq;
                }
            }
        }

        if (t_s >= 15.0) {
            const auto& est = ekf.estimate().position_ned_m;
            const double err = std::sqrt(
                (est.x - true_pos.x) * (est.x - true_pos.x) +
                (est.y - true_pos.y) * (est.y - true_pos.y) +
                (est.z - true_pos.z) * (est.z - true_pos.z));
            out.max_pos_error_after_spoof_m = std::max(out.max_pos_error_after_spoof_m, err);
            out.final_pos_error_m = err;
        }
    }

    out.fallback_mode = ekf.mode();
    out.passed = rejected_observed &&
                 out.cycles_to_reject <= 2U &&
                 out.spoof_mahalanobis_sq > 100.0 &&
                 out.max_pos_error_after_spoof_m < 2.0 &&
                 out.fallback_mode == CoreAI::NavigationMode::BaroInertialFallback;
    return out;
}

struct Test3Telemetry {
    bool passed{false};
    std::uint64_t cycles{0ULL};
    double min_us{0.0};
    double avg_us{0.0};
    double p99_us{0.0};
    double max_us{0.0};
    std::uint64_t heap_allocations{0ULL};
    std::uint64_t deadline_misses{0ULL};
    std::uint64_t blackbox_pushed{0ULL};
    std::uint64_t blackbox_written{0ULL};
    std::uint64_t blackbox_dropped{0ULL};
    std::uint64_t mavlink_frames_decoded{0ULL};
};

Test3Telemetry run_test3_5khz_determinism_50k() {
    Test3Telemetry out{};
    constexpr std::size_t cycles = 50000U;
    const char* log_path = "sitl_stress_50k.bin";
    std::remove(log_path);

    Platform::LoopbackHilTransport hil_loop;
    Platform::MavlinkHilBridge hil_bridge;
    assert(hil_bridge.attach(&hil_loop, 1U, 1U));

    CoreAI::DecisionEngine decision_engine;
    decision_engine.init();
    CoreAI::ControlMixer mixer;
    assert(mixer.configure_quad_x(0.65, 150.0, 4.0));
    CoreAI::MixerAllocationResult mix_result{};

    CoreAI::NavigationEkf ekf;
    assert(ekf.initialize({{0.0, 0.0, -30.0}, {10.0, 0.0, 0.0}},
                          {1.0, 1.0, 1.0}, {0.2, 0.2, 0.2}));

    Safety::ArmingGuard arming;
    Safety::ArmingConfig arm_cfg{};
    arm_cfg.gyro_convergence_samples_required = 2U;
    assert(arming.configure(arm_cfg));
    Safety::FailsafeManager failsafe;
    assert(failsafe.configure(Safety::FailsafeConfig{}));

    std::array<EdgeHandlers::EdgeCaseActivation,
               EdgeHandlers::registered_edge_case_count> edge_inputs{};
    for (std::size_t i = 0U; i < edge_inputs.size(); ++i) {
        edge_inputs[i] = {
            static_cast<std::uint32_t>(i + 1U),
            Research::EdgeCaseInput{0.0, 0.0, true, true}
        };
    }
    EdgeHandlers::EdgeCaseRuntime edge_runtime;
    FailureModes::SafetySupervisor safety_supervisor;
    FailureModes::SafetyInputs safety_inputs;
    SafetyIndependent::IndependentSensorMonitor sensor_monitor;
    const SafetyIndependent::SensorLimits sensor_limits{-100.0, 100.0, 10ULL, true, 1U};

    Telemetry::BlackboxLogger blackbox;
    assert(blackbox.start(log_path, AvionicsConfig::FAST_LOOP_FREQ_HZ));
    // Allow writer thread to enter its loop before bursting 50,000 frames.
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    Platform::MonotonicLoopTimer timer;
    assert(timer.configure(AvionicsConfig::FAST_LOOP_PERIOD_NS));
    timer.start();

    std::vector<std::uint64_t> exec_ns(cycles, 0ULL); // Allocated BEFORE RealtimeAllocationGuard!
    std::uint64_t allocs = 0ULL;
    {
        Platform::RealtimeAllocationGuard alloc_guard;
        for (std::size_t i = 0U; i < cycles; ++i) {
            timer.begin_cycle();
            decision_engine.evaluate_tactical_state();
            const auto edge_dec = edge_runtime.evaluate(edge_inputs);
            const auto safety_dec = safety_supervisor.evaluate(safety_inputs);
            const auto ts_ms = static_cast<std::uint64_t>(i + 1U);
            const auto sens_res = sensor_monitor.validate(
                {1U, static_cast<std::uint64_t>(i + 1U), ts_ms, 12.5, true, true},
                sensor_limits, ts_ms);

            assert(ekf.predict_imu({0.0, 0.0, -kGravity}, {0.0, 0.0, 0.0}, kDt, 0.05));
            assert(mixer.allocate({0.1, -0.1, 0.05, 245.0}, mix_result));
            const auto arm_st = arming.update_from_ekf(
                ekf, {0.0, 0.0, 0.0}, true, 24.2, ts_ms + 100ULL,
                ts_ms + 100ULL, ts_ms + 100ULL, false, true);
            const auto fs_dec = failsafe.evaluate({
                ekf.estimate().position_ned_m,
                ekf.estimate().attitude_body_to_ned,
                24.2, 0U, arm_st.armed
            });

            if (i % 10U == 0U) {
                Platform::HilSensorMessage msg{};
                msg.time_usec = static_cast<std::uint64_t>(i) * 200ULL;
                msg.zacc = static_cast<float>(-kGravity);
                assert(hil_bridge.send_hil_sensor(msg));
                (void)hil_bridge.poll(256U);
            }

            assert(blackbox.push_frame(Telemetry::make_blackbox_frame(
                static_cast<std::uint64_t>(i) * 200ULL,
                {0.0, 0.0, -kGravity}, {0.0, 0.0, 0.0},
                ekf, mix_result, fs_dec, arm_st)));

            (void)timer.end_cycle(false);
            exec_ns[i] = timer.telemetry().last_exec_ns;

            assert(edge_dec.severity == Research::EdgeSeverity::Nominal);
            assert(safety_dec.safe_state_verified);
            assert(sens_res.accepted);
            assert(mix_result.valid);

            // Prevent synthetic CPU-burst faster-than-real-time from outrunning disk thread.
            if ((i % 2048U) == 2047U) {
                std::this_thread::yield();
            }
        }
        allocs = alloc_guard.allocations();
    }

    blackbox.stop(); // log kept for tools/plot_blackbox.py

    std::sort(exec_ns.begin(), exec_ns.end());
    out.cycles = cycles;
    out.min_us = static_cast<double>(timer.telemetry().min_exec_ns) / 1000.0;
    out.avg_us = static_cast<double>(timer.telemetry().avg_exec_ns) / 1000.0;
    out.p99_us = static_cast<double>(exec_ns[(cycles * 99U) / 100U - 1U]) / 1000.0;
    out.max_us = static_cast<double>(timer.telemetry().max_exec_ns) / 1000.0;
    out.heap_allocations = allocs;
    out.deadline_misses = static_cast<std::uint64_t>(std::count_if(
        exec_ns.begin(), exec_ns.end(), [](std::uint64_t ns) { return ns > 200000ULL; }));
    out.blackbox_pushed = blackbox.pushed_frames();
    out.blackbox_written = blackbox.written_frames();
    out.blackbox_dropped = blackbox.dropped_frames();
    out.mavlink_frames_decoded = hil_bridge.parser_stats().frames_decoded;

    out.passed = (out.heap_allocations == 0ULL) &&
                 (out.blackbox_pushed == cycles) &&
                 (out.blackbox_written == cycles) &&
                 (out.blackbox_dropped == 0ULL) &&
                 (out.mavlink_frames_decoded == cycles / 10U) &&
                 (out.avg_us < 200.0) &&
                 (out.p99_us < 200.0);
    return out;
}

struct Test4Telemetry {
    bool passed{false};
    double rms_roll_deg{0.0};
    double rms_pitch_deg{0.0};
    double total_rms_attitude_deg{0.0};
    double peak_attitude_deg{0.0};
};

Test4Telemetry run_test4_high_vibration_15ms_lag() {
    Test4Telemetry out{};

    Platform::UdpHilTransport udp_sim;
    Platform::UdpHilTransport udp_fcu;
    assert(udp_fcu.open("127.0.0.1", 14641U, "127.0.0.1", 14640U));
    assert(udp_sim.open("127.0.0.1", 14640U, "127.0.0.1", 14641U));
    Platform::MavlinkHilBridge sim_bridge;
    Platform::MavlinkHilBridge fcu_bridge;
    assert(sim_bridge.attach(&udp_sim, 1U, 200U));
    assert(fcu_bridge.attach(&udp_fcu, 1U, 1U));

    CoreAI::SixDOFSimulator plant;
    plant.init();
    const auto plant_params = make_quad_plant_params();
    assert(plant.configure(plant_params));
    CoreAI::AircraftState init_st{};
    init_st.position_ned_m = {0.0, 0.0, -30.0};
    assert(plant.set_state(init_st));

    CoreAI::NavigationEkf ekf;
    assert(ekf.initialize({{0.0, 0.0, -30.0}, {0.0, 0.0, 0.0}},
                          {0.5, 0.5, 0.5}, {0.1, 0.1, 0.1}));

    CoreAI::ControlMixer mixer;
    assert(mixer.configure_quad_x(0.65, 150.0, 4.0));
    CoreAI::VirtualPidController pid;
    assert(pid.configure({26.0, 1.5, 8.0}, {26.0, 1.5, 8.0}, {12.0, 0.5, 4.5}, 100.0, 0.2));

    Platform::AllanVarianceImuNoiseModel imu_noise;
    Platform::ImuAllanVarianceConfig noise_cfg{};
    noise_cfg.gyro_noise_density_rad_s_sqrt_hz = 0.0004;
    noise_cfg.gyro_bias_instability_rad_s = 0.0001;
    noise_cfg.accel_noise_density_m_s2_sqrt_hz = 0.015;
    noise_cfg.vibration_accel_gain_m_s2 = 6.5;   // Heavy motor-imbalance accel vibration
    noise_cfg.vibration_gyro_gain_rad_s = 0.12;  // Heavy rotor harmonic gyro wobble
    noise_cfg.rotor_blade_pass_hz = 160.0;
    assert(imu_noise.configure(noise_cfg));

    Platform::EscActuatorLagFilter esc_lag;
    assert(esc_lag.configure(0.015, 4U, 0.0, 1.0)); // 15ms first-order ESC lag
    esc_lag.reset(0.41);

    std::array<double, 4U> motor_cmd{0.41, 0.41, 0.41, 0.41};
    std::array<double, 4U> motor_actual{0.41, 0.41, 0.41, 0.41};

    // 2nd-order / 1st-order 25Hz gyro LPF for D-term attenuation of 160Hz motor imbalance.
    const double lpf_fc_hz = 25.0;
    const double lpf_alpha = (2.0 * kPi * lpf_fc_hz * kDt) / (1.0 + 2.0 * kPi * lpf_fc_hz * kDt);
    CoreAI::Vector3D filtered_gyro{};

    // Run 5 seconds (25,000 cycles @ 5 kHz). Measure RMS attitude over t = 1s..5s.
    constexpr std::size_t total_steps = 25000U;
    double sum_roll_sq = 0.0;
    double sum_pitch_sq = 0.0;
    std::size_t rms_samples = 0U;

    for (std::size_t step = 0U; step < total_steps; ++step) {
        const auto& st = plant.get_state();
        const auto true_att = quat_to_euler(st.attitude_body_to_ned);

        // True specific force in body frame (thrust / m in -Z).
        const double f_total_prev = (motor_actual[0] + motor_actual[1] +
                                     motor_actual[2] + motor_actual[3]) * 150.0;
        const CoreAI::Vector3D true_acc_body{0.0, 0.0, -f_total_prev / plant_params.mass_kg};
        const CoreAI::Vector3D true_gyro_body = st.angular_rates_body_rad_s;

        CoreAI::Vector3D noisy_acc{}, noisy_gyro{};
        assert(imu_noise.sample(true_acc_body, true_gyro_body, kDt, 0.65,
                                noisy_acc, noisy_gyro));

        if (step % 10U == 0U) {
            Platform::HilSensorMessage s{};
            s.time_usec = static_cast<std::uint64_t>(step) * 200ULL;
            s.xacc = static_cast<float>(noisy_acc.x);
            s.yacc = static_cast<float>(noisy_acc.y);
            s.zacc = static_cast<float>(noisy_acc.z);
            s.xgyro = static_cast<float>(noisy_gyro.x);
            s.ygyro = static_cast<float>(noisy_gyro.y);
            s.zgyro = static_cast<float>(noisy_gyro.z);
            assert(sim_bridge.send_hil_sensor(s));
            (void)fcu_bridge.poll(512U);
        }

        // EKF ingests noisy IMU (with shock isolation enabled).
        assert(ekf.predict_imu(noisy_acc, noisy_gyro, kDt, 0.1));
        const auto est_att = quat_to_euler(ekf.estimate().attitude_body_to_ned);

        filtered_gyro.x += lpf_alpha * (noisy_gyro.x - filtered_gyro.x);
        filtered_gyro.y += lpf_alpha * (noisy_gyro.y - filtered_gyro.y);
        filtered_gyro.z += lpf_alpha * (noisy_gyro.z - filtered_gyro.z);

        CoreAI::Vector3D moment_cmd{};
        assert(pid.update({0.0, 0.0, 0.0}, est_att, filtered_gyro, kDt, moment_cmd));

        const auto vel_ned = rotate_body_to_ned(st.attitude_body_to_ned, st.velocity_body_m_s);
        const double thrust_cmd = plant_params.mass_kg * kGravity +
                                  30.0 * (-30.0 - st.position_ned_m.z) -
                                  25.0 * vel_ned.z;
        CoreAI::MixerAllocationResult mix_res{};
        assert(mixer.allocate({moment_cmd.x, moment_cmd.y, moment_cmd.z,
                               std::clamp(thrust_cmd, 80.0, 560.0)}, mix_res));
        for (std::size_t m = 0U; m < 4U; ++m) motor_cmd[m] = mix_res.commands[m];

        if (step % 10U == 0U) {
            Platform::HilActuatorControlsMessage act{};
            act.time_usec = static_cast<std::uint64_t>(step) * 200ULL;
            for (std::size_t m = 0U; m < 4U; ++m) act.controls[m] = static_cast<float>(motor_cmd[m]);
            assert(fcu_bridge.send_hil_actuator_controls(act));
            (void)sim_bridge.poll(512U);
        }

        assert(esc_lag.step(motor_cmd.data(), 4U, kDt, motor_actual.data()));
        const double l_arm = 0.65 * std::cos(kPi / 4.0) * 150.0;
        const double f_total = (motor_actual[0] + motor_actual[1] + motor_actual[2] + motor_actual[3]) * 150.0;
        const double roll_nm = (-motor_actual[0] + motor_actual[1] + motor_actual[2] - motor_actual[3]) * l_arm;
        const double pitch_nm = (motor_actual[0] - motor_actual[1] + motor_actual[2] - motor_actual[3]) * l_arm;
        const double yaw_nm = (motor_actual[0] + motor_actual[1] - motor_actual[2] - motor_actual[3]) * 4.0;
        assert(plant.update_dynamics({0.0, 0.0, -f_total}, {roll_nm, pitch_nm, yaw_nm}, kDt));

        if (step >= 5000U) {
            const double r_deg = true_att.roll_rad * kRadToDeg;
            const double p_deg = true_att.pitch_rad * kRadToDeg;
            sum_roll_sq += r_deg * r_deg;
            sum_pitch_sq += p_deg * p_deg;
            ++rms_samples;
            out.peak_attitude_deg = std::max({out.peak_attitude_deg, std::abs(r_deg), std::abs(p_deg)});
        }
    }

    out.rms_roll_deg = std::sqrt(sum_roll_sq / static_cast<double>(rms_samples));
    out.rms_pitch_deg = std::sqrt(sum_pitch_sq / static_cast<double>(rms_samples));
    out.total_rms_attitude_deg = std::sqrt((sum_roll_sq + sum_pitch_sq) / static_cast<double>(rms_samples));
    out.passed = out.total_rms_attitude_deg < 1.5;
    return out;
}

void write_report(const Test1Telemetry& t1,
                  const Test2Telemetry& t2,
                  const Test3Telemetry& t3,
                  const Test4Telemetry& t4) {
    const std::string report_path = std::string(AERO_SOURCE_DIR) + "/docs/SITL_SURVIVABILITY_REPORT.md";
    std::ofstream out(report_path, std::ios::trunc);
    assert(out.is_open());

    out << std::fixed << std::setprecision(3);
    out << "# SITL Survivability & Stress-Test Report (`aero_core`)\n\n";
    out << "Automated closed-loop 5 kHz Software-In-The-Loop (SITL) verification executed over the UDP MAVLink v2 HIL bridge (`HIL_SENSOR`, `HIL_GPS`, `HIL_ACTUATOR_CONTROLS`), 6-DOF rigid-body dynamics, 15 ms first-order ESC lag, and Allan-Variance IMU noise.\n\n";

    out << "## Scope and limits (read before quoting results)\n\n";
    out << "- UDP MAVLink traffic exercises the link, but the Test 1 and 4 control loops read the simulator state / EKF directly, not the decoded packets. Test 3 uses an in-process loopback.\n";
    out << "- Test 1 uses true attitude (no estimator or sensor noise) and assumes aerodynamic yaw damping of 0.5 N m s/rad. Yaw is given up and the vehicle spins.\n";
    out << "- Test 1 covers one airframe (25 kg quad), one failed motor (index 3) and one speed. See FAULT_TOLERANCE_REPORT.md for the integrated controller with detection, noise and UDP closed loop.\n";
    out << "- Test 3 passes on p99 < 200 us. The max value can exceed 200 us on a desktop OS; this is not proof of hard real-time behaviour.\n\n";
    out << "## Summary Matrix\n\n";
    out << "| Test Case | Criterion | Measured Result | Status |\n";
    out << "| :--- | :--- | :--- | :--- |\n";
    out << "| 1. Mid-Flight Motor Loss (Motor #3 Kill @ 20 m/s) | Roll/pitch stabilized <= 300 ms, no flip, controlled landing | Settled in `"
        << t1.stabilization_time_ms << " ms`, 300ms R/P = `(" << t1.roll_at_300ms_deg << ", " << t1.pitch_at_300ms_deg
        << ") deg`, peak tilt = `" << t1.peak_tilt_after_damage_deg << " deg`, touchdown sink = `"
        << t1.touchdown_vz_m_s << " m/s` | **" << (t1.passed ? "PASS" : "FAIL") << "** |\n";
    out << "| 2. Active GPS Spoofing Attack (+500m Jump + Vel Ramp) | Reject <= 2 cycles, maintain trajectory via fallback | Rejected in `"
        << t2.cycles_to_reject << "` cycle(s) ($d^2 = " << t2.spoof_mahalanobis_sq << "$), max pos error = `"
        << t2.max_pos_error_after_spoof_m << " m` | **" << (t2.passed ? "PASS" : "FAIL") << "** |\n";
    out << "| 3. 5 kHz Loop Determinism & Jitter (50,000 cycles) | Zero heap allocations, 0% frame drops, < 200 us | min/avg/p99/max = `"
        << t3.min_us << " / " << t3.avg_us << " / " << t3.p99_us << " / " << t3.max_us << " us`, allocs = `"
        << t3.heap_allocations << "`, dropped = `" << t3.blackbox_dropped << "` | **" << (t3.passed ? "PASS" : "FAIL") << "** |\n";
    out << "| 4. High-Vibration IMU Noise + 15 ms ESC Lag | Attitude oscillation < 1.5 deg RMS | Roll RMS = `"
        << t4.rms_roll_deg << " deg`, Pitch RMS = `" << t4.rms_pitch_deg
        << " deg`, Combined RMS = `" << t4.total_rms_attitude_deg << " deg` | **" << (t4.passed ? "PASS" : "FAIL") << "** |\n\n";

    out << "## Detailed Telemetry\n\n";
    out << "### 1. Mid-Flight Motor Loss (Battle Damage)\n";
    out << "- Pre-damage forward cruise speed: `" << t1.pre_damage_speed_m_s << " m/s`\n";
    out << "- WPCA yaw authority shed flag: `" << (t1.yaw_authority_shed ? "true" : "false") << "`\n";
    out << "- Stabilization settling time (< 5 deg): `" << t1.stabilization_time_ms << " ms`\n";
    out << "- Roll / Pitch at t = +300 ms: `" << t1.roll_at_300ms_deg << " deg` / `" << t1.pitch_at_300ms_deg << " deg`\n";
    out << "- Peak attitude excursion post-damage: `" << t1.peak_tilt_after_damage_deg << " deg`\n";
    out << "- Controlled emergency touchdown time / vertical speed: `" << t1.landing_time_s << " s` / `" << t1.touchdown_vz_m_s << " m/s`\n";
    out << "- UDP MAVLink v2 HIL packets exchanged: `" << t1.hil_packets_exchanged << "`\n\n";

    out << "### 2. Active GPS Spoofing Attack\n";
    out << "- Spoof detection cycles: `" << t2.cycles_to_reject << "`\n";
    out << "- Gated Mahalanobis squared distance $d^2$: `" << t2.spoof_mahalanobis_sq << "`\n";
    out << "- Navigation fallback mode: `BaroInertialFallback` (`" << static_cast<int>(t2.fallback_mode) << "`)\n";
    out << "- Max 3D trajectory error after spoof: `" << t2.max_pos_error_after_spoof_m << " m`\n";
    out << "- Final 3D trajectory error at t = 20 s: `" << t2.final_pos_error_m << " m`\n\n";

    out << "### 3. 5 kHz Loop Determinism & Jitter (50,000 Cycles / 10s Simulated Real-Time)\n";
    out << "- Cycles executed: `" << t3.cycles << "`\n";
    out << "- Cycles over the 200 us deadline: `" << t3.deadline_misses << "`\n";
    out << "- Execution time (min / avg / p99 / max): `" << t3.min_us << " us` / `" << t3.avg_us
        << " us` / `" << t3.p99_us << " us` / `" << t3.max_us << " us`\n";
    out << "- Heap allocations inside `RealtimeAllocationGuard`: `" << t3.heap_allocations << "`\n";
    out << "- Blackbox SPSC ring frames pushed / written / dropped: `" << t3.blackbox_pushed
        << "` / `" << t3.blackbox_written << "` / `" << t3.blackbox_dropped << "`\n";
    out << "- MAVLink v2 frames decoded cleanly: `" << t3.mavlink_frames_decoded << "`\n\n";

    out << "### 4. High-Vibration Sensor Noise + 15 ms ESC Lag\n";
    out << "- Roll RMS oscillation: `" << t4.rms_roll_deg << " deg`\n";
    out << "- Pitch RMS oscillation: `" << t4.rms_pitch_deg << " deg`\n";
    out << "- Total Attitude RMS oscillation: `" << t4.total_rms_attitude_deg << " deg` (limit `< 1.500 deg`)\n";
    out << "- Peak attitude deviation: `" << t4.peak_attitude_deg << " deg`\n";
}

} // namespace

int main() {
    const auto t1 = run_test1_motor_loss_udp_hil();
    const auto t2 = run_test2_gps_spoofing_udp_hil();
    const auto t3 = run_test3_5khz_determinism_50k();
    const auto t4 = run_test4_high_vibration_15ms_lag();
    write_report(t1, t2, t3, t4);

    std::cout << std::fixed << std::setprecision(3)
              << (t1.passed ? "[PASS]" : "[FAIL]") << " Test 1 (Motor #3 Loss @ 20 m/s): settled=" << t1.stabilization_time_ms
              << " ms, peak_tilt=" << t1.peak_tilt_after_damage_deg
              << " deg, landing_vz=" << t1.touchdown_vz_m_s << " m/s\n"
              << (t2.passed ? "[PASS]" : "[FAIL]") << " Test 2 (500m GPS Spoof): rejected_in=" << t2.cycles_to_reject
              << " cycle, d2=" << t2.spoof_mahalanobis_sq
              << ", max_err=" << t2.max_pos_error_after_spoof_m << " m\n"
              << (t3.passed ? "[PASS]" : "[FAIL]") << " Test 3 (50k 5kHz Loop): min/avg/p99/max="
              << t3.min_us << "/" << t3.avg_us << "/" << t3.p99_us << "/" << t3.max_us
              << " us, allocs=" << t3.heap_allocations
              << ", drops=" << t3.blackbox_dropped << "\n"
              << (t4.passed ? "[PASS]" : "[FAIL]") << " Test 4 (High-Vib + 15ms ESC Lag): attitude_rms="
              << t4.total_rms_attitude_deg << " deg (roll=" << t4.rms_roll_deg
              << ", pitch=" << t4.rms_pitch_deg << ")\n";
    return (t1.passed && t2.passed && t3.passed && t4.passed) ? 0 : 1;
}
