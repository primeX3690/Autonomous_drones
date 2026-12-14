// Closed-loop motor-loss campaign for CoreAI::FaultTolerantQuad.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/flight_dynamics/fault_tolerant_quad.hpp"
#include "core_ai/flight_dynamics/six_dof.hpp"
#include "core_ai/sensor_fusion/navigation_ekf.hpp"
#include "platform/mavlink_hil_bridge.hpp"
#include "safety/failsafe_manager.hpp"
#include <cassert>
#include <cstdio>
#include <fstream>
#include "portable_rng.hpp"
#include <string>

namespace {
using CoreAI::Quaternion;
using CoreAI::Vector3D;
constexpr double dt = 0.0002, g = 9.80665;

Vector3D rot(const Quaternion& q, const Vector3D& v, double sign) {
    const double x = sign * q.x, y = sign * q.y, z = sign * q.z;
    const double cx = y * v.z - z * v.y, cy = z * v.x - x * v.z, cz = x * v.y - y * v.x;
    return {v.x + 2.0 * (q.w * cx + y * cz - z * cy), v.y + 2.0 * (q.w * cy + z * cx - x * cz),
            v.z + 2.0 * (q.w * cz + x * cy - y * cx)};
}

struct Case {
    std::size_t motor{2U};
    double speed{20.0}, alt{25.0}, fail_t{3.0}, mass{1.0}, inertia{1.0}, lag{0.015};
    double wind_n{0.0}, wind_e{0.0};
    double detect_s{0.008};
    double gust{0.0}, esc_noise{0.0};
    std::size_t steps{400000U};
    bool sensors{false};  // EKF + noisy sensors over UDP MAVLink
    unsigned seed{1U};
};
struct Result {
    bool detected{false}, landed{false}, pass{false};
    int which{-1};
    double detect_ms{0}, max_tilt{0}, sink{0}, ground_speed{0}, att_err{0};
    unsigned shocks{0};
};

Result run(const Case& c) {
    Result out{};
    CoreAI::SixDOFSimulator plant;
    plant.init();
    CoreAI::SimulationParameters p{};
    p.mass_kg = 25.0 * c.mass;
    p.inertia = {1.2 * c.inertia, 1.2 * c.inertia, 2.2 * c.inertia, 0.0};
    p.gravity_ned_m_s2 = {0.0, 0.0, g};
    p.reference_area_m2 = 0.25;
    p.zero_lift_drag_coefficient = 0.35;
    p.lift_curve_slope_per_rad = 0.0;
    p.reference_span_m = 1.3;
    p.reference_chord_m = 1.3;
    assert(plant.configure(p));
    CoreAI::AircraftState init{};
    init.position_ned_m = {0.0, 0.0, -c.alt};
    init.velocity_body_m_s = {c.speed, 0.0, 0.0};
    init.attitude_body_to_ned = {1.0, 0.0, 0.0, 0.0};
    assert(plant.set_state(init));

    CoreAI::FaultTolerantQuad fc;
    CoreAI::FtConfig ft{};
    ft.detect_s = c.detect_s;
    assert(fc.configure(ft));
    CoreAI::NavigationEkf ekf;
    assert(ekf.initialize({{0.0, 0.0, -c.alt}, {c.speed, 0.0, 0.0}}, {0.5, 0.5, 0.5}, {0.1, 0.1, 0.1}));
    CoreAI::NavigationSurvivabilityConfig nav{};
    nav.imu_shock_jerk_limit_m_s3 = 1.0e5;  // default 250 flags ordinary 5 kHz noise
    nav.gravity_tilt_alignment = false;
    assert(ekf.configure_survivability(nav));

    Platform::UdpHilTransport us, uf;
    Platform::MavlinkHilBridge sim, fcu;
    if (c.sensors) {
        assert(uf.open("127.0.0.1", 14711U, "127.0.0.1", 14710U));
        assert(us.open("127.0.0.1", 14710U, "127.0.0.1", 14711U));
        assert(sim.attach(&us, 1U, 200U));
        assert(fcu.attach(&uf, 1U, 1U));
    }
    PortableRng noise(c.seed);
    const double mean_thrust = 25.0 * g / 600.0;
    std::array<double, 4U> cmd{mean_thrust, mean_thrust, mean_thrust, mean_thrust}, act = cmd;
    const double L = 0.65 * 0.70710678118654752 * 150.0;

    for (std::size_t k = 0U; k < c.steps; ++k) {
        const double t = static_cast<double>(k) * dt;
        const auto st = plant.get_state();
        const Quaternion q = st.attitude_body_to_ned;
        const Vector3D vel = rot(q, st.velocity_body_m_s, 1.0);
        const bool failed = t >= c.fail_t;
        for (std::size_t m = 0U; m < 4U; ++m) act[m] += (cmd[m] - act[m]) * dt / (c.lag + dt);
        if (failed) act[c.motor] = 0.0;

        // Drag from wind relative to still-air model.
        const double gust = c.gust * std::max(0.0, std::sin(2.0943951 * t));  // 1.5 s gusts
        const Vector3D wind_body = rot(q, {2.0 * c.wind_n + gust, 2.0 * c.wind_e - gust, 0.0}, -1.0);
        const double thrust = 150.0 * (act[0] + act[1] + act[2] + act[3]);

        CoreAI::FtState s{};
        s.esc_feedback = act;  // ESC telemetry is not a HIL message; passed directly
        if (c.esc_noise > 0.0)
            for (auto& f : s.esc_feedback) f = std::max(0.0, f + c.esc_noise * noise.normal());
        if (!c.sensors) {
            s.attitude = q;
            s.rates = st.angular_rates_body_rad_s;
            s.velocity_ned = vel;
            s.altitude_m = -st.position_ned_m.z;
        } else {
            const Vector3D w = st.angular_rates_body_rad_s;
            const Vector3D mag = rot(q, {1.0, 0.0, 0.0}, -1.0);
            Platform::HilSensorMessage m{};
            m.time_usec = k * 200ULL;
            m.xacc = static_cast<float>(wind_body.x / p.mass_kg + 0.15 * noise.normal());
            m.yacc = static_cast<float>(wind_body.y / p.mass_kg + 0.15 * noise.normal());
            m.zacc = static_cast<float>((wind_body.z - thrust) / p.mass_kg + 0.15 * noise.normal());
            m.xgyro = static_cast<float>(w.x + 0.01 * noise.normal() + 0.0002);
            m.ygyro = static_cast<float>(w.y + 0.01 * noise.normal() - 0.0002);
            m.zgyro = static_cast<float>(w.z + 0.01 * noise.normal() + 0.0002);
            m.xmag = static_cast<float>(mag.x + 0.01 * noise.normal());
            m.ymag = static_cast<float>(mag.y + 0.01 * noise.normal());
            m.zmag = static_cast<float>(mag.z + 0.01 * noise.normal());
            m.pressure_alt = static_cast<float>(-st.position_ned_m.z + 0.3 * noise.normal());
            assert(sim.send_hil_sensor(m));
            assert(fcu.poll(512U) >= 1U);
            const auto rx = fcu.latest_sensor();
            const Vector3D gyro{rx.xgyro, rx.ygyro, rx.zgyro};
            assert(ekf.predict_imu({rx.xacc, rx.yacc, rx.zacc}, gyro, dt, 0.1));
            if (k % 100U == 0U) {
                (void)ekf.update_barometric_altitude(rx.pressure_alt, 0.09);
                (void)ekf.update_magnetometer({rx.xmag, rx.ymag, rx.zmag}, {1.0, 0.0, 0.0},
                                              {1e-4, 1e-4, 1e-4});
            }
            if (k % 500U == 0U) {
                (void)ekf.update_gnss_position({st.position_ned_m.x + 0.5 * noise.normal(),
                                                st.position_ned_m.y + 0.5 * noise.normal(),
                                                st.position_ned_m.z + 0.8 * noise.normal()},
                                               {0.25, 0.25, 0.64});
            }
            const auto& e = ekf.estimate();
            s.attitude = e.attitude_body_to_ned;
            s.rates = gyro;
            s.velocity_ned = e.velocity_ned_m_s;
            s.altitude_m = -e.position_ned_m.z;
            const Vector3D a = rot(q, {0, 0, -1}, 1.0), b = rot(s.attitude, {0, 0, -1}, 1.0);
            out.att_err = std::max(out.att_err, std::acos(std::clamp(
                a.x * b.x + a.y * b.y + a.z * b.z, -1.0, 1.0)) * 57.29578);
        }

        const double pitch = std::clamp(-0.20 * (c.speed - s.velocity_ned.x) - 0.004 * c.speed, -0.35, 0.35);
        std::array<double, 4U> next{};
        if (!fc.step(s, pitch, c.alt, dt, next)) return out;
        if (c.sensors) {
            Platform::HilActuatorControlsMessage a{};
            a.time_usec = k * 200ULL;
            for (std::size_t m = 0U; m < 4U; ++m) a.controls[m] = static_cast<float>(next[m]);
            assert(fcu.send_hil_actuator_controls(a));
            assert(sim.poll(512U) >= 1U);
            for (std::size_t m = 0U; m < 4U; ++m) cmd[m] = sim.latest_actuator_controls().controls[m];
        } else {
            cmd = next;
        }
        if (!out.detected && fc.failed_motor() >= 0) {
            out.detected = true;
            out.which = fc.failed_motor();
            out.detect_ms = (t - c.fail_t) * 1000.0;
        }
        const Vector3D moment{(-act[0] + act[1] + act[2] - act[3]) * L,
                              (act[0] - act[1] + act[2] - act[3]) * L,
                              (act[0] + act[1] - act[2] - act[3]) * 4.0 - 0.5 * st.angular_rates_body_rad_s.z};
        if (!plant.update_dynamics({wind_body.x, wind_body.y, wind_body.z - thrust}, moment, dt)) return out;
        const Vector3D up = rot(plant.get_state().attitude_body_to_ned, {0, 0, -1}, 1.0);
        out.max_tilt = std::max(out.max_tilt, std::acos(std::clamp(-up.z, -1.0, 1.0)) * 57.29578);
        if (plant.get_state().position_ned_m.z >= 0.0) {
            const Vector3D v = rot(plant.get_state().attitude_body_to_ned,
                                   plant.get_state().velocity_body_m_s, 1.0);
            out.landed = true;
            out.sink = v.z;
            out.ground_speed = std::hypot(v.x, v.y);
            break;
        }
    }
    out.shocks = ekf.diagnostics().imu_shock_count;
    out.pass = out.detected && out.which == static_cast<int>(c.motor) && out.detect_ms >= 0.0 &&
               out.landed && out.max_tilt < 75.0 && out.sink < 3.5;
    return out;
}
}  // namespace

int main() {
    Safety::FailsafeManager fs;
    assert(fs.configure(Safety::FailsafeConfig{}));
    Safety::FailsafeInputs ground{};
    ground.battery_voltage_v = 24.0;
    ground.failed_actuator_count = 2U;
    ground.armed = false;
    for (int i = 0; i < 100; ++i) assert(!fs.evaluate(ground).parachute_deploy_trigger);

    std::ofstream md(std::string(AERO_SOURCE_DIR) + "/docs/FAULT_TOLERANCE_REPORT.md");
    md << "# Motor-loss fault tolerance (SITL)\n\nPass: correct motor detected, thrust-axis tilt < 75 deg, "
          "touchdown sink < 3.5 m/s. Horizontal touchdown speed is reported but is not a pass criterion.\n\n";
    bool all = true;
    auto table = [&](const char* title, bool sensors) {
        md << "## " << title << "\n\n| Motor | Detect ms | Max tilt deg | Sink m/s | Ground speed m/s | Result |\n|---|---|---|---|---|---|\n";
        for (std::size_t m = 0U; m < 4U; ++m) {
            Case c{};
            c.motor = m;
            c.sensors = sensors;
            const Result r = run(c);
            char line[200];
            std::snprintf(line, sizeof line, "| %zu | %.1f | %.1f | %.2f | %.2f | %s |\n", m, r.detect_ms,
                          r.max_tilt, r.sink, r.ground_speed, r.pass ? "PASS" : "FAIL");
            md << line;
            std::printf("%s %s", title, line);
            if (sensors) std::printf("   att_err=%.2f shocks=%u\n", r.att_err, r.shocks);
            all = all && r.pass;
        }
        md << "\n";
    };
    table("True state", false);
    table("EKF + noise over UDP", true);

    // Randomised campaigns. Gate: tilt < 75 deg everywhere; tilt <= 45 deg only
    // where motor lag is 20 ms or less. The full-lag rows are reported as measured.
    md << "## Randomised motor loss (true state, 8 ms detection)\n\n300 runs per row: speed 0-20 m/s, height 10-60 m, "
          "mass +-15%, inertia +-20%, wind as a drag force.\n\n| Motor lag ms | Seed | Passed | Worst tilt deg | "
          "Runs over 45 deg | Worst sink m/s |\n|---|---|---|---|---|---|\n";
    constexpr int runs = 300;
    int full_over45 = 0;
    for (const double max_lag : {0.020, 0.030}) {
        for (const unsigned seed : {2026U, 7U, 99U}) {
            PortableRng rng(seed);
            int passed = 0, over45 = 0;
            double worst_tilt = 0, worst_sink = 0;
            for (int i = 0; i < runs; ++i) {
                Case c{};
                c.motor = rng.next() % 4U;
                c.speed = rng.uniform(0, 20);
                c.alt = rng.uniform(10, 60);
                c.fail_t = rng.uniform(2, 5);
                c.mass = rng.uniform(0.85, 1.15);
                c.inertia = rng.uniform(0.8, 1.2);
                c.lag = rng.uniform(0.01, max_lag);
                c.wind_n = rng.uniform(-5, 5);
                c.wind_e = rng.uniform(-5, 5);
                const Result r = run(c);
                passed += r.pass ? 1 : 0;
                over45 += r.max_tilt > 45.0 ? 1 : 0;
                worst_tilt = std::max(worst_tilt, r.max_tilt);
                worst_sink = std::max(worst_sink, r.sink);
            }
            char line[200];
            std::snprintf(line, sizeof line, "| 10-%.0f | %u | %d/%d | %.1f | %d | %.2f |\n", max_lag * 1000.0, seed,
                          passed, runs, worst_tilt, over45, worst_sink);
            md << line;
            std::printf("%s", line);
            all = all && passed == runs && worst_tilt < 75.0;
            if (max_lag < 0.025) all = all && over45 == 0;
            else full_over45 += over45;
        }
    }
    md << "\n**45 deg requirement over the full 10-30 ms lag range: " << (full_over45 ? "NOT MET" : "met") << "** ("
       << full_over45 << " of 900 runs over 45 deg). It is met when motor lag is 20 ms or less. During the peak the "
          "healthy pair is at full throttle and the opposite motor at zero, so gains cannot lower it; detection time "
          "and motor lag set it. Real motor lag must be measured on a test stand.\n";

    // Healthy closed-loop flights with gusts and noisy ESC feedback.
    PortableRng rng(11U);
    int false_alarms = 0;
    for (int i = 0; i < 200; ++i) {
        Case c{};
        c.motor = 0U;
        c.fail_t = 1.0e9;
        c.speed = rng.uniform(0, 20);
        c.alt = rng.uniform(30, 60);
        c.mass = rng.uniform(0.85, 1.15);
        c.lag = rng.uniform(0.01, 0.04);
        c.wind_n = rng.uniform(-5, 5);
        c.wind_e = rng.uniform(-5, 5);
        c.gust = rng.uniform(5, 15);
        c.esc_noise = 0.03;
        c.seed = 1000U + static_cast<unsigned>(i);
        c.steps = 50000U;  // 10 s
        false_alarms += run(c).detected ? 1 : 0;
    }
    md << "\n## False detections\n\n" << false_alarms << " of 200 healthy 10 s gust flights (motor lag 10-40 ms, ESC "
          "feedback noise 3% of full scale) declared a failure.\n\n## Limits\n\n"
          "- Detection needs per-motor ESC feedback, passed directly with no transport delay.\n"
          "- Controller constants were tuned in this simulator.\n"
          "- Sensor noise and aerodynamic yaw damping (0.5 N m s/rad) are assumed values.\n"
          "- Simulation only. No hardware or HIL evidence.\n";
    std::printf("false alarms %d/200\n", false_alarms);
    all = all && false_alarms == 0;
    return all ? 0 : 1;
}
