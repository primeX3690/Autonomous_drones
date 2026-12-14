#ifndef CORE_AI_FAULT_TOLERANT_QUAD_HPP
#define CORE_AI_FAULT_TOLERANT_QUAD_HPP
// Quad-X flight loop: cascaded PID + mixer when healthy, rotor-loss
// detection from ESC feedback, then reduced-attitude emergency landing.
// Fixed memory, no heap. Research code, not flight software.
#include "core_ai/flight_dynamics/control_allocation.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace CoreAI {
struct FtState {
    Quaternion attitude{1.0, 0.0, 0.0, 0.0};
    Vector3D rates{}, velocity_ned{};
    double altitude_m{0.0};
    std::array<double, 4U> esc_feedback{};  // measured normalised motor output
};

struct FtConfig {
    // ESC feedback must stay low this long before a motor is declared failed.
    // Peak tilt depends strongly on this: see docs/FAULT_TOLERANCE_REPORT.md.
    double detect_s{0.008};
    // Full collective on the healthy pair spins up yaw sooner, which brings the
    // remaining opposite rotor to where it can stop the tip-over.
    double boost_s{0.8}, boost_total{2.0};  // total in motor units (2 = both full)
    // Never drop collective so far that roll/pitch authority is lost.
    double hold_s{3.0}, min_down_early{9.0}, min_down_late{7.0};  // m/s^2
    // Motor-out WPCA priorities (roll and pitch are 1.0). The thrust row is in
    // newtons, so it needs a small weight next to moments in newton metres.
    double yaw_weight{0.02}, thrust_weight{0.01};
    double opposite_cut_s{0.04};  // diagonal partner held off after detection
    // Damping on filtered angular acceleration during the fault.
    double rate_ff{0.5}, rate_ff_tau_s{0.01};
};

class FaultTolerantQuad {
public:
    static constexpr double mass_kg = 25.0, gravity = 9.80665;
    static constexpr double motor_n = 150.0, arm_m = 0.65;

    bool configure(const FtConfig& cfg = {}) {
        *this = FaultTolerantQuad{};
        ft_ = cfg;
        MixerConfig mc{};
        const double a = arm_m * 0.70710678118654752 * motor_n;
        mc.effectiveness[0] = {-a, a, a, -a};
        mc.effectiveness[1] = {a, -a, a, -a};
        mc.effectiveness[2] = {4.0, 4.0, -4.0, -4.0};
        mc.effectiveness[3] = {motor_n, motor_n, motor_n, motor_n};
        mc.damaged_axis_weights = {1.0, 1.0, ft_.yaw_weight, ft_.thrust_weight};
        return mixer_.configure(mc) &&
               pid_.configure({28.0, 2.0, 8.5}, {28.0, 2.0, 8.5}, {14.0, 0.5, 5.0}, 120.0, 0.25);
    }
    int failed_motor() const noexcept { return failed_; }

    bool step(const FtState& s, double desired_pitch, double desired_alt_m, double dt,
              std::array<double, 4U>& out) {
        detect(s.esc_feedback, dt);
        if (failed_ >= 0 && since_fault_ == 0.0) {
            (void)mixer_.set_actuator_health(static_cast<std::size_t>(failed_), 0.0);
            previous_ = s.rates;
        }
        const Quaternion& q = s.attitude;
        if (failed_ < 0) {
            const EulerAngles att{
                std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y)),
                std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0)),
                std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
            Vector3D m{};
            if (!pid_.update({0.0, desired_pitch, att.yaw_rad}, att, s.rates, dt, m)) return false;
            const double vz_des = std::clamp(-0.8 * (desired_alt_m - s.altitude_m), -3.0, 3.0);
            const double thrust = std::clamp(mass_kg * gravity + 120.0 * (s.velocity_ned.z - vz_des),
                                             60.0, 580.0);
            MixerAllocationResult r{};
            if (!mixer_.allocate({m.x, m.y, m.z, thrust}, r)) return false;
            for (std::size_t i = 0U; i < 4U; ++i) out[i] = r.commands[i];
        } else {
            since_fault_ += dt;
            const double ramp = std::clamp((since_fault_ - 1.0) / 4.0, 0.0, 1.0);
            const double vz_des = s.altitude_m < 5.0 ? 0.8 : 2.0;
            const double ax = ramp * std::clamp(-0.3 * s.velocity_ned.x, -2.0, 2.0);
            const double ay = ramp * std::clamp(-0.3 * s.velocity_ned.y, -2.0, 2.0);
            const double floor = since_fault_ < ft_.hold_s ? ft_.min_down_early : ft_.min_down_late;
            const double az = -std::clamp(gravity + 4.0 * (s.velocity_ned.z - vz_des), floor, 15.0);
            const double n = std::sqrt(ax * ax + ay * ay + az * az);
            const Vector3D up = ned_to_body(q, {ax / n, ay / n, az / n});
            // Reduced attitude: follow the spin about the thrust axis, correct tilt only.
            const Vector3D w = s.rates;
            const double blend = dt / (ft_.rate_ff_tau_s + dt);
            const double p_dot = accel_.x, q_dot = accel_.y;
            accel_.x += ((w.x - previous_.x) / dt - accel_.x) * blend;
            accel_.y += ((w.y - previous_.y) / dt - accel_.y) * blend;
            previous_ = w;
            constexpr double ix = 1.2, iy = 1.2, iz = 2.2, axis_gain = 6.0, rate_gain = 20.0;
            const double p_des = axis_gain * up.y - w.z * up.x;
            const double q_des = -axis_gain * up.x - w.z * up.y;
            const double mx = ix * rate_gain * (p_des - w.x) + (iz - iy) * w.y * w.z - ft_.rate_ff * p_dot;
            const double my = iy * rate_gain * (q_des - w.y) + (ix - iz) * w.x * w.z - ft_.rate_ff * q_dot;
            const double thrust = since_fault_ < ft_.boost_s ? ft_.boost_total * motor_n : mass_kg * n;
            MixerAllocationResult r{};
            if (!mixer_.allocate({mx, my, 0.0, thrust}, r)) return false;
            for (std::size_t i = 0U; i < 4U; ++i) out[i] = r.commands[i];
            if (since_fault_ < ft_.opposite_cut_s) out[static_cast<std::size_t>(failed_) ^ 1U] = 0.0;
        }
        command_ = out;
        return true;
    }

private:
    static Vector3D ned_to_body(const Quaternion& q, const Vector3D& v) {
        const double x = -q.x, y = -q.y, z = -q.z;
        const double cx = y * v.z - z * v.y, cy = z * v.x - x * v.z, cz = x * v.y - y * v.x;
        return {v.x + 2.0 * (q.w * cx + y * cz - z * cy),
                v.y + 2.0 * (q.w * cy + z * cx - x * cz),
                v.z + 2.0 * (q.w * cz + x * cy - y * cx)};
    }
    // A motor is failed when it stays far below its expected (lagged) output.
    void detect(const std::array<double, 4U>& fb, double dt) noexcept {
        for (std::size_t i = 0U; i < 4U; ++i) {
            expected_[i] += (command_[i] - expected_[i]) * dt / (0.02 + dt);
            const bool bad = expected_[i] > 0.15 && fb[i] < 0.4 * expected_[i];
            streak_[i] = bad ? streak_[i] + dt : 0.0;
            if (failed_ < 0 && streak_[i] >= ft_.detect_s - 1e-9) failed_ = static_cast<int>(i);
        }
    }
    FtConfig ft_{};
    Vector3D previous_{}, accel_{};
    ControlMixer mixer_{};
    VirtualPidController pid_{};
    std::array<double, 4U> command_{}, expected_{}, streak_{};
    double since_fault_{0.0};
    int failed_{-1};
};
} // namespace CoreAI
#endif
