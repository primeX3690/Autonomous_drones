// SITL campaigns for the 1,500 kg civilian fixed-wing profile.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/flight_dynamics/fixed_wing_uav.hpp"
#include <cassert>
#include <cstdio>
#include <fstream>
#include "portable_rng.hpp"
#include <cstdlib>
#include <string>
#include <vector>

namespace {
using namespace CoreAI;
namespace FW = CoreAI::FixedWing;
constexpr double dt = 0.005, deg = 57.29577951308232;

struct Case {
    double tas{200.0}, mass{1.0}, inertia{1.0}, duration{120.0};
    double course{0.0};          // commanded track, rad
    double gust_e{0.0};          // crosswind, applied from 20 s to 60 s
    double outage_start{1e9}, outage_end{1e9};
    double tas_bias{0.0}, hdg_bias{0.0}, wind_change{0.0};
    int jam{-1};
    double jam_pos{0.0}, fail_t{20.0};
    bool engine_fail{false}, land{false};
    double alt0{1500.0};
    double lag_scale{1.0}, slew_scale{1.0};  // plant actuators differ from the detector model
    double head_wind{0.0}, side_wind{0.0};  // steady wind, landing runs
    unsigned seed{1U};
};
struct Result {
    double bank{}, alpha{}, beta{}, xte{}, end_xte{}, end_bank{}, alt_loss{}, nav_err{};
    double v_min{1e9}, v_max{}, sink{};
    int detected_jam{-1};
    bool engine_detected{}, finite{true}, touchdown{};
    double td_sink{}, td_speed{}, td_tas{}, td_bank{}, td_pitch{}, distance{};
};

Vector3D rot(const Quaternion& q, const Vector3D& v, double sign) {
    const double x = sign * q.x, y = sign * q.y, z = sign * q.z;
    const double cx = y * v.z - z * v.y, cy = z * v.x - x * v.z, cz = x * v.y - y * v.x;
    return {v.x + 2.0 * (q.w * cx + y * cz - z * cy), v.y + 2.0 * (q.w * cy + z * cx - x * cz),
            v.z + 2.0 * (q.w * cz + x * cy - y * cx)};
}

Result run(const Case& c) {
    Result out{};
    SixDOFSimulator plant;
    plant.init();
    SimulationParameters p{};
    p.mass_kg = FW::P.mass_kg * c.mass;
    p.inertia = {FW::P.ixx * c.inertia, FW::P.iyy * c.inertia, FW::P.izz * c.inertia, 0.0};
    assert(plant.configure(p));  // reference area 0: aerodynamics come from FW::loads
    AircraftState init{};
    init.position_ned_m = {0.0, 0.0, -c.alt0};
    init.velocity_body_m_s = {c.tas, 0.0, 0.0};
    init.attitude_body_to_ned = {std::cos(c.course / 2), 0.0, 0.0, std::sin(c.course / 2)};
    assert(plant.set_state(init));

    FW::Autopilot ap;
    assert(ap.configure(c.course, c.alt0, c.tas));
    FW::DeadReckoning nav;
    PortableRng noise(c.seed);
    FW::Surfaces act{};
    FW::Command cmd{};
    cmd.throttle = 0.6;
    double thrust = 0.6 * FW::thrust_available(c.alt0);

    const auto steps = static_cast<std::size_t>(c.duration / dt);
    for (std::size_t k = 0U; k < steps; ++k) {
        const double t = static_cast<double>(k) * dt;
        const AircraftState st = plant.get_state();
        const Quaternion q = st.attitude_body_to_ned;
        const Vector3D vg = rot(q, st.velocity_body_m_s, 1.0);
        Vector3D wind{-c.head_wind * std::cos(c.course) - c.side_wind * std::sin(c.course),
                      -c.head_wind * std::sin(c.course) + c.side_wind * std::cos(c.course), 0.0};
        if (t > 20.0 && t < 60.0) wind.y += c.gust_e * 0.5 * (1.0 - std::cos(3.14159265 * std::min(t - 20.0, 2.0) / 2.0));
        if (t > c.outage_start) wind.y += c.wind_change * std::min((t - c.outage_start) / 60.0, 1.0);
        const Vector3D wb = rot(q, wind, -1.0);
        const Vector3D air{st.velocity_body_m_s.x - wb.x, st.velocity_body_m_s.y - wb.y,
                           st.velocity_body_m_s.z - wb.z};
        const double tas = std::sqrt(air.x * air.x + air.y * air.y + air.z * air.z);

        for (std::size_t i = 0U; i < FW::surfaces; ++i)
            act[i] = FW::actuator_step(act[i], cmd.surface[i], FW::P.actuator_lag_s * c.lag_scale,
                                       FW::surface_slew * c.slew_scale, dt);
        if (c.jam >= 0 && t >= c.fail_t) act[static_cast<std::size_t>(c.jam)] = c.jam_pos;
        thrust += (cmd.throttle * FW::thrust_available(-st.position_ned_m.z) - thrust) * dt / (FW::P.engine_lag_s + dt);
        if (c.engine_fail && t >= c.fail_t) thrust = 0.0;

        FW::Sensed s{};
        s.roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
        s.pitch = std::asin(std::clamp(2 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
        const double psi = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
        s.heading = psi + c.hdg_bias + 0.002 * noise.normal();
        s.rates = {st.angular_rates_body_rad_s.x + 0.002 * noise.normal(), st.angular_rates_body_rad_s.y + 0.002 * noise.normal(),
                   st.angular_rates_body_rad_s.z + 0.002 * noise.normal()};
        s.tas = tas + c.tas_bias + 0.3 * noise.normal();
        s.beta = std::asin(std::clamp(air.y / tas, -1.0, 1.0)) + 0.002 * noise.normal();
        s.altitude = -st.position_ned_m.z + 0.3 * noise.normal();
        s.alpha = std::atan2(air.z, air.x) + 0.002 * noise.normal();
        s.climb = -vg.z;
        const bool gnss = t < c.outage_start || t >= c.outage_end;
        nav.update(gnss, st.position_ned_m.x + 2.0 * noise.normal(), st.position_ned_m.y + 2.0 * noise.normal(),
                   vg.x + 0.1 * noise.normal(), vg.y + 0.1 * noise.normal(), s.tas, s.heading, dt);
        s.north = nav.north; s.east = nav.east; s.v_north = nav.v_north; s.v_east = nav.v_east;
        for (std::size_t i = 0U; i < FW::surfaces; ++i) s.surface[i] = act[i] + 0.01 * noise.normal();
        s.thrust_n = thrust + 30.0 * noise.normal();
        assert(ap.step(s, dt, cmd));

        Vector3D f{}, m{};
        FW::loads(air, st.angular_rates_body_rad_s, act, thrust, -st.position_ned_m.z, f, m);
        if (!plant.update_dynamics(f, m, dt)) { out.finite = false; break; }

        const double xte = -std::sin(c.course) * st.position_ned_m.x + std::cos(c.course) * st.position_ned_m.y;
        out.bank = std::max(out.bank, std::abs(s.roll) * deg);
        out.alpha = std::max(out.alpha, std::abs(std::atan2(air.z, air.x)) * deg);
        out.beta = std::max(out.beta, std::abs(std::asin(std::clamp(air.y / tas, -1.0, 1.0))) * deg);
        out.xte = std::max(out.xte, std::abs(xte));
        out.alt_loss = std::max(out.alt_loss, c.alt0 + st.position_ned_m.z);
        out.v_min = std::min(out.v_min, tas);
        out.v_max = std::max(out.v_max, tas);
        if (!gnss) out.nav_err = std::max(out.nav_err, std::hypot(nav.north - st.position_ned_m.x,
                                                                  nav.east - st.position_ned_m.y));
        out.end_xte = std::abs(xte);
        out.end_bank = std::abs(s.roll) * deg;
        out.sink = vg.z;
        if (c.land && st.position_ned_m.z >= -0.0) {
            out.touchdown = true;
            out.td_sink = vg.z;
            out.td_speed = std::hypot(vg.x, vg.y);
            out.td_tas = tas;
            out.td_bank = std::abs(s.roll) * deg;
            out.td_pitch = s.pitch * deg;
            out.distance = std::hypot(st.position_ned_m.x, st.position_ned_m.y);
            break;
        }
    }
    out.detected_jam = ap.jammed_surface();
    out.engine_detected = ap.engine_out();
    return out;
}
struct Campaign {
    int gust{}, gnss{}, jam{}, jam_detected{}, land{}, alarms{};
    double gust_bank{}, gust_end{}, nav_max{}, jam_bank{}, jam_loss{}, sink_max{}, speed_max{}, tas_min{1e9},
        dist_max{};
};

Campaign campaign(unsigned seed) {
    Campaign k{};
    PortableRng rng(seed);
    auto u = [&](double a, double b) { return rng.uniform(a, b); };
    auto base = [&](int i) {
        Case c{};
        c.tas = u(180, 220); c.mass = u(0.9, 1.1); c.inertia = u(0.85, 1.15);
        c.alt0 = u(500, 3000); c.lag_scale = u(0.7, 1.3); c.slew_scale = u(0.8, 1.2);
        c.course = u(-3.14, 3.14); c.seed = seed * 1000U + static_cast<unsigned>(i);
        return c;
    };
    for (int i = 0; i < 100; ++i) {  // crosswind gust
        Case c = base(i);
        c.gust_e = (i % 2 ? 1.0 : -1.0) * u(5, 15);
        c.duration = 180.0;
        const Result r = run(c);
        k.gust += r.finite && r.bank < 40 && r.beta < 8 && r.end_xte < 100 && r.alt_loss < 50;
        k.gust_bank = std::max(k.gust_bank, r.bank); k.gust_end = std::max(k.gust_end, r.end_xte);
    }
    for (int i = 0; i < 100; ++i) {  // 300 s GNSS outage
        Case c = base(100 + i);
        c.outage_start = 60.0; c.outage_end = 360.0; c.duration = 600.0;
        c.tas_bias = u(-1, 1); c.hdg_bias = u(-0.5, 0.5) / deg; c.wind_change = u(-3, 3);
        const Result r = run(c);
        k.gnss += r.finite && r.nav_err < 2000 && r.end_xte < 100;
        k.nav_max = std::max(k.nav_max, r.nav_err);
    }
    for (int i = 0; i < 300; ++i) {  // one surface jams
        Case c = base(200 + i);
        c.jam = i % 6; c.jam_pos = c.jam < 4 ? u(-1, 1) : u(0, 1); c.fail_t = u(10, 30); c.duration = 150.0;
        const Result r = run(c);
        k.jam += r.finite && r.bank < 60 && r.alpha < 15 && r.alt_loss < 150 && r.end_bank < 5 && r.end_xte < 200;
        k.jam_detected += r.detected_jam == c.jam;
        k.jam_bank = std::max(k.jam_bank, r.bank); k.jam_loss = std::max(k.jam_loss, r.alt_loss);
    }
    for (int i = 0; i < 100; ++i) {  // engine out, glide and touch down
        Case c = base(500 + i);
        c.engine_fail = true; c.land = true; c.duration = 900.0;
        c.head_wind = u(-5, 10); c.side_wind = u(-7, 7);
        const Result r = run(c);
        k.land += r.finite && r.engine_detected && r.touchdown && r.td_sink <= 2.5 && r.td_bank < 5 &&
                  r.td_pitch > -2 && r.td_pitch < 15 && r.alpha < 15 && r.td_tas > 40;
        k.sink_max = std::max(k.sink_max, r.td_sink); k.speed_max = std::max(k.speed_max, r.td_speed);
        k.tas_min = std::min(k.tas_min, r.td_tas); k.dist_max = std::max(k.dist_max, r.distance);
    }
    for (int i = 0; i < 100; ++i) {  // healthy gust flights
        Case c = base(600 + i);
        c.gust_e = u(-15, 15);
        const Result r = run(c);
        k.alarms += r.detected_jam >= 0 || r.engine_detected;
    }
    return k;
}
}  // namespace

int main(int argc, char** argv) {
    // Arguments are seeds (default 501 502 503). Seed 2026 was the development seed.
    std::vector<unsigned> seeds;
    for (int i = 1; i < argc; ++i) seeds.push_back(static_cast<unsigned>(std::strtoul(argv[i], nullptr, 10)));
    if (seeds.empty()) seeds = {501U, 502U, 503U};
    std::ofstream md(std::string(AERO_SOURCE_DIR) + "/docs/FIXED_WING_SITL_REPORT_" + std::to_string(seeds[0]) + ".md");
    md << "# 1,500 kg civilian fixed-wing UAV: SITL results\n\nSimulation only. 500-3000 m, ISA density, 180-220 m/s "
          "cruise, CD0 0.022, k 0.0557, CLmax 1.2, 11 kN sea-level static thrust, surfaces 35 ms lag and 80 deg/s. "
          "All aerodynamic and engine values are assumed. Each run varies mass +-10%, inertia +-15%, actuator lag "
          "+-30% and slew +-20% (the fault detector keeps the nominal model).\n\nJam threshold (0.08 for 0.1 s) was "
          "fixed before these seeds were run. Gains, including the flare gain, were tuned on seed 2026 only.\n\n"
          "| Seed | Gust | GNSS outage | Jam recovered | Jam detected | Engine-out landing | False faults |\n"
          "|---|---|---|---|---|---|---|\n";
    bool all = true;
    Campaign worst{};
    for (const unsigned seed : seeds) {
        const Campaign k = campaign(seed);
        char line[240];
        std::snprintf(line, sizeof line, "| %u | %d/100 | %d/100 | %d/300 | %d/300 | %d/100 | %d/100 |\n", seed, k.gust,
                      k.gnss, k.jam, k.jam_detected, k.land, k.alarms);
        md << line;
        std::printf("%s", line);
        std::fflush(stdout);
        all = all && k.gust == 100 && k.gnss == 100 && k.jam == 300 && k.land == 100 && k.alarms == 0;
        worst.gust_bank = std::max(worst.gust_bank, k.gust_bank); worst.gust_end = std::max(worst.gust_end, k.gust_end);
        worst.nav_max = std::max(worst.nav_max, k.nav_max); worst.jam_bank = std::max(worst.jam_bank, k.jam_bank);
        worst.jam_loss = std::max(worst.jam_loss, k.jam_loss); worst.sink_max = std::max(worst.sink_max, k.sink_max);
        worst.speed_max = std::max(worst.speed_max, k.speed_max); worst.tas_min = std::min(worst.tas_min, k.tas_min);
        worst.dist_max = std::max(worst.dist_max, k.dist_max);
    }
    char line[500];
    std::snprintf(line, sizeof line, "Worst cases: gust bank %.1f deg, final track error %.0f m; outage position error "
                  "%.0f m; jam bank %.1f deg, altitude loss %.0f m; touchdown sink %.2f m/s, ground speed %.0f m/s, "
                  "lowest touchdown airspeed %.0f m/s; glide up to %.1f km.", worst.gust_bank, worst.gust_end,
                  worst.nav_max, worst.jam_bank, worst.jam_loss, worst.sink_max, worst.speed_max, worst.tas_min,
                  worst.dist_max / 1000.0);
    std::printf("%s\n", line);
    md << "\n" << line << "\n\nUndetected jams are those stuck close to the commanded position; they count as "
          "recovered only if the flight still meets the limits.\n\n## Limits\n\n- Landing is on flat ground "
          "wherever the glide ends: no site or runway selection, no terrain, no de-crab, no ground roll or gear "
          "loads, no ground effect. A radar altimeter is assumed.\n- Touchdown is fast; gear and field length "
          "are not sized.\n- Jam combined with engine out, and double faults, are not tested.\n- Single engine.\n";
    return all ? 0 : 1;
}
