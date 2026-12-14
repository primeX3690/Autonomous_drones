#ifndef CORE_AI_FIXED_WING_UAV_HPP
#define CORE_AI_FIXED_WING_UAV_HPP
// Civilian 1,500 kg cargo / survey fixed-wing UAV: plant model, fault detection,
// surface reallocation, autopilot and air-data dead reckoning.
// Aerodynamic coefficients and maximum thrust are ASSUMED. Research code only.
#include "core_ai/flight_dynamics/airframe_profile.hpp"
#include "core_ai/flight_dynamics/control_allocation.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace CoreAI::FixedWing {
inline constexpr AirframeProfile P = airframe_profile(Airframe::CargoFixedWing1500kg);
inline constexpr double g = 9.80665;
inline constexpr double max_static_thrust_n = 11000.0;  // sea level (assumed)
inline constexpr double cd0 = 0.022, induced_k = 0.0557; // k = 1/(pi e AR), e = 0.8
inline constexpr double cl_alpha = 4.0, cl_zero = 0.05, cl_max = 1.2;
inline constexpr double surface_slew = 4.0;              // units/s, 80 deg/s at 20 deg travel
inline constexpr double glide_tas = 75.0, flare_height_m = 50.0;

// ISA troposphere.
inline double air_density(double altitude_m) noexcept {
    return 1.225 * std::pow(1.0 - 2.25577e-5 * std::clamp(altitude_m, 0.0, 11000.0), 4.2561);
}
inline double thrust_available(double altitude_m) noexcept {
    return max_static_thrust_n * std::pow(air_density(altitude_m) / 1.225, 0.7);
}
// First-order lag with a rate limit: the actuator model and the fault detector's copy.
inline double actuator_step(double position, double command, double lag_s, double slew, double dt) noexcept {
    return position + std::clamp((command - position) * dt / (lag_s + dt), -slew * dt, slew * dt);
}
inline constexpr double chord_m = P.wing_area_m2 / P.span_m;
inline constexpr std::size_t surfaces = 6U;
// Order: left outboard, left inboard, right inboard, right outboard elevon,
// left split rudder, right split rudder. Elevons -1..1 (+ trailing edge down),
// split rudders 0..1 (open).
inline constexpr std::array<double, surfaces> cl_eff{0.035, 0.020, -0.020, -0.035, 0.0, 0.0};
inline constexpr std::array<double, surfaces> cm_eff{-0.022, -0.030, -0.030, -0.022, 0.0, 0.0};
inline constexpr std::array<double, surfaces> cn_eff{0.0, 0.0, 0.0, 0.0, -0.015, 0.015};
using Surfaces = std::array<double, surfaces>;

struct Sensed {
    double roll{}, pitch{}, heading{};  // rad
    Vector3D rates{};                   // rad/s
    double tas{}, beta{}, alpha{};      // air data
    double altitude{}, climb{};         // m above flat ground (radar altimeter), m/s
    double north{}, east{}, v_north{}, v_east{};  // navigation solution
    Surfaces surface{};                 // position feedback
    double thrust_n{};                  // engine feedback
};
struct Command {
    Surfaces surface{};
    double throttle{};
};

// GNSS when valid; otherwise airspeed + heading + last estimated wind.
struct DeadReckoning {
    double north{}, east{}, wind_n{}, wind_e{}, v_north{}, v_east{};
    void update(bool gnss, double gn, double ge, double gvn, double gve,
                double tas, double heading, double dt) noexcept {
        const double an = tas * std::cos(heading), ae = tas * std::sin(heading);
        if (gnss) {
            wind_n += (gvn - an - wind_n) * dt / 5.0;
            wind_e += (gve - ae - wind_e) * dt / 5.0;
            north = gn; east = ge; v_north = gvn; v_east = gve;
        } else {
            v_north = an + wind_n; v_east = ae + wind_e;
            north += v_north * dt; east += v_east * dt;
        }
    }
};

enum class Phase { Cruise, Glide, Flare };

class Autopilot {
public:
    // Holds the line through the origin on `course`, at altitude and airspeed.
    bool configure(double course, double altitude, double airspeed) {
        *this = Autopilot{};
        course_ = course; alt_ref_ = altitude; v_ref_ = airspeed;
        MixerConfig c{};
        c.actuator_count = surfaces;
        for (std::size_t i = 0U; i < surfaces; ++i) {
            c.effectiveness[0][i] = cl_eff[i];
            c.effectiveness[1][i] = cm_eff[i];
            c.effectiveness[2][i] = cn_eff[i];
            c.min_command[i] = i < 4U ? -1.0 : 0.0;
            c.max_command[i] = 1.0;
        }
        c.nominal_axis_weights = {1.0, 1.0, 0.5, 0.0};
        c.damaged_axis_weights = {1.0, 1.0, 0.08, 0.0};  // yaw yields to roll/pitch
        return mixer_.configure(c);
    }
    int jammed_surface() const noexcept { return jammed_; }
    bool engine_out() const noexcept { return engine_out_; }
    Phase phase() const noexcept { return phase_; }

    bool step(const Sensed& s, double dt, Command& out) {
        detect(s, dt);
        const double v = std::max(s.tas, 60.0);
        const double xte = -std::sin(course_) * s.north + std::cos(course_) * s.east;
        const double track = std::atan2(s.v_east, s.v_north);
        const double err = std::remainder(course_ - std::atan(xte / 3000.0) - track, 6.283185307179586);
        if (engine_out_) phase_ = (phase_ == Phase::Flare || s.altitude < flare_height_m) ? Phase::Flare : Phase::Glide;
        const double bank_limit = phase_ == Phase::Flare ? 0.05 : 0.6;
        const double bank = std::clamp(std::atan(v * 0.12 * err / g), -bank_limit, bank_limit);
        const double turn = g * std::tan(s.roll) / v;

        double pitch_cmd = 0.0;
        if (!engine_out_) {
            const double climb_cmd = std::clamp(0.1 * (alt_ref_ - s.altitude), -8.0, 8.0);
            pitch_int_ = std::clamp(pitch_int_ + 0.001 * (climb_cmd - s.climb) * dt, -0.1, 0.1);
            pitch_cmd = std::clamp(0.012 + climb_cmd / v + 0.003 * (climb_cmd - s.climb) + pitch_int_,
                                   -0.2, 0.2);
        } else if (phase_ == Phase::Glide) {  // fixed airspeed down to the flare
            pitch_int_ = std::clamp(pitch_int_ + 0.0005 * (s.tas - glide_tas) * dt, -0.15, 0.15);
            pitch_cmd = std::clamp(0.003 * (s.tas - glide_tas) + pitch_int_, -0.25, 0.15);
        } else {  // flare: sink rate falls with height, touching down near 0.8 m/s
            const double sink_ref = 0.8 + std::max(s.altitude, 0.0) / 6.0;
            const double gamma = std::asin(std::clamp(s.climb / v, -0.5, 0.5));
            const double gamma_cmd = std::asin(std::clamp(-sink_ref / v, -0.5, 0.5));
            pitch_cmd = std::clamp(s.alpha + gamma_cmd + 0.5 * (gamma_cmd - gamma), -0.15, 0.25);
        }
        const Vector3D want{std::clamp(2.0 * (bank - s.roll), -0.6, 0.6),
                            std::clamp((phase_ == Phase::Flare ? 3.0 : 1.5) * (pitch_cmd - s.pitch), -0.2, 0.2) + turn * std::sin(s.roll),
                            turn * std::cos(s.roll)};
        const std::array<double, 3> e{want.x - s.rates.x, want.y - s.rates.y, want.z - s.rates.z};
        for (std::size_t i = 0U; i < 3U; ++i) integ_[i] = std::clamp(integ_[i] + e[i] * dt, -2.0, 2.0);
        const double qs = 0.5 * air_density(s.altitude) * v * v * P.wing_area_m2;
        double cl = P.ixx * (4.0 * e[0] + 2.0 * integ_[0]) / (qs * P.span_m);
        double cm = P.iyy * (4.0 * e[1] + 2.0 * integ_[1]) / (qs * chord_m);
        double cn = P.izz * (2.0 * e[2] + 0.5 * integ_[2] + 4.0 * s.beta) / (qs * P.span_m);
        if (jammed_ >= 0) {  // cancel the stuck surface with the other five
            const auto j = static_cast<std::size_t>(jammed_);
            cl -= cl_eff[j] * jam_pos_; cm -= cm_eff[j] * jam_pos_; cn -= cn_eff[j] * jam_pos_;
        }
        MixerAllocationResult r{};
        if (!mixer_.allocate({cl, cm, cn, 0.0}, r)) return false;
        for (std::size_t i = 0U; i < surfaces; ++i) command_[i] = out.surface[i] = r.commands[i];

        if (engine_out_) {
            out.throttle = 0.0;
        } else {
            thr_int_ = std::clamp(thr_int_ + 0.004 * (v_ref_ - s.tas) * dt, -0.4, 0.4);
            out.throttle = std::clamp(0.6 + 0.03 * (v_ref_ - s.tas) + thr_int_, 0.05, 1.0);
        }
        throttle_ = out.throttle;
        return true;
    }
private:
    void detect(const Sensed& s, double dt) noexcept {
        for (std::size_t i = 0U; i < surfaces; ++i) {
            expected_[i] = actuator_step(expected_[i], command_[i], P.actuator_lag_s, surface_slew, dt);
            streak_[i] = std::abs(s.surface[i] - expected_[i]) > 0.08 ? streak_[i] + dt : 0.0;
            if (jammed_ < 0 && streak_[i] >= 0.1) {
                jammed_ = static_cast<int>(i);
                jam_pos_ = s.surface[i];
                (void)mixer_.set_actuator_health(i, 0.0);
            }
        }
        thrust_model_ += (throttle_ * thrust_available(s.altitude) - thrust_model_) * dt / (P.engine_lag_s + dt);
        engine_streak_ = thrust_model_ > 500.0 && s.thrust_n < 0.4 * thrust_model_ ? engine_streak_ + dt : 0.0;
        if (engine_streak_ >= 0.5) engine_out_ = true;
    }
    ControlMixer mixer_{};
    Surfaces command_{}, expected_{}, streak_{};
    std::array<double, 3> integ_{};
    double course_{}, alt_ref_{}, v_ref_{}, pitch_int_{}, thr_int_{}, throttle_{};
    double thrust_model_{}, engine_streak_{}, jam_pos_{};
    int jammed_{-1};
    bool engine_out_{false};
    Phase phase_{Phase::Cruise};
};

// Body-frame aerodynamic and thrust loads. `air` is velocity relative to the air.
inline void loads(const Vector3D& air, const Vector3D& w, const Surfaces& d, double thrust,
                  double altitude_m, Vector3D& force, Vector3D& moment) noexcept {
    const double v = std::max(std::sqrt(air.x * air.x + air.y * air.y + air.z * air.z), 1.0);
    const double a = std::atan2(air.z, air.x), b = std::asin(std::clamp(air.y / v, -1.0, 1.0));
    const double qs = 0.5 * air_density(altitude_m) * v * v * P.wing_area_m2;
    const double flap = d[0] + d[1] + d[2] + d[3];
    const double lift_c = std::clamp(cl_zero + cl_alpha * a + 0.03 * flap, -cl_max, cl_max);
    const double drag_c = cd0 + induced_k * lift_c * lift_c + 0.02 * (d[4] + d[5]) +
                          0.002 * (std::abs(d[0]) + std::abs(d[1]) + std::abs(d[2]) + std::abs(d[3]));
    double cl = -0.06 * b - 0.40 * w.x * P.span_m / (2.0 * v);
    double cm = -0.20 * a - 2.0 * w.y * chord_m / (2.0 * v);
    double cn = 0.04 * b - 0.08 * w.z * P.span_m / (2.0 * v);
    for (std::size_t i = 0U; i < surfaces; ++i) {
        cl += cl_eff[i] * d[i]; cm += cm_eff[i] * d[i]; cn += cn_eff[i] * d[i];
    }
    force = {qs * (-drag_c * std::cos(a) + lift_c * std::sin(a)) + thrust, qs * -0.3 * b,
             qs * (-drag_c * std::sin(a) - lift_c * std::cos(a))};
    moment = {qs * P.span_m * cl, qs * chord_m * cm, qs * P.span_m * cn};
}
}  // namespace CoreAI::FixedWing
#endif
