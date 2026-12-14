#ifndef CORE_AI_ROTOR_LOSS_CONTROLLER_HPP
#define CORE_AI_ROTOR_LOSS_CONTROLLER_HPP
// Reduced-attitude control for a quad-X with any one motor failed.
// Yaw is given up; only the thrust axis is controlled. No heap, fixed cost.
#include <algorithm>
#include <array>
#include <cstddef>

namespace CoreAI {
struct RotorLossInput {
    double up_x, up_y, up_z;   // desired thrust direction, unit vector, body frame
    double p, q, r;            // body rates, rad/s
    double thrust_n;           // collective thrust
};
struct RotorLossConfig {
    double ix{1.2}, iy{1.2}, iz{2.2};
    double axis_gain{6.0}, rate_gain{20.0};
    double arm_moment_n_m{0.0};    // moment per unit motor command
    double motor_thrust_n{150.0};
};
inline std::array<double, 4U> rotor_loss_allocate(const RotorLossConfig& c,
                                                  const RotorLossInput& in,
                                                  std::size_t failed) noexcept {
    // Track the spin about the thrust axis; correct only the axis tilt.
    const double p_des = c.axis_gain * in.up_y - in.r * in.up_x;
    const double q_des = -c.axis_gain * in.up_x - in.r * in.up_y;
    const double mx = c.ix * c.rate_gain * (p_des - in.p) + (c.iz - c.iy) * in.q * in.r;
    const double my = c.iy * c.rate_gain * (q_des - in.q) + (c.ix - c.iz) * in.p * in.r;
    const double roll = mx / c.arm_moment_n_m;
    const double pitch = my / c.arm_moment_n_m;
    const double total = in.thrust_n / c.motor_thrust_n;
    // Keep collective thrust exact even when the opposite rotor saturates.
    constexpr std::array<double, 4U> rs{-1.0, 1.0, 1.0, -1.0};  // roll signs
    constexpr std::array<double, 4U> ps{1.0, -1.0, 1.0, -1.0};  // pitch signs
    const std::size_t opp = failed ^ 1U;                        // diagonal partner
    const std::size_t a = failed < 2U ? 2U : 0U;                // healthy diagonal
    const double f_opp = std::clamp(0.5 * (roll * rs[opp] + pitch * ps[opp]),
                                    0.0, std::min(1.0, std::max(total, 0.0)));
    const double pair = total - f_opp;
    const double diff = 0.5 * (rs[a] * roll + ps[a] * pitch);
    std::array<double, 4U> out{};
    out[opp] = f_opp;
    out[a] = std::clamp(0.5 * (pair + diff), 0.0, 1.0);
    out[a + 1U] = std::clamp(0.5 * (pair - diff), 0.0, 1.0);
    return out;
}
} // namespace CoreAI
#endif
