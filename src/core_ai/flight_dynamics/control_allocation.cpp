#include "core_ai/flight_dynamics/control_allocation.hpp"
#include <algorithm>
#include <cmath>
namespace CoreAI {
namespace {
bool finite(double value) { return std::isfinite(value); }

bool finite_angles(const EulerAngles& angles) {
    return finite(angles.roll_rad) && finite(angles.pitch_rad) && finite(angles.yaw_rad);
}

bool finite_vector(const Vector3D& vector) {
    return finite(vector.x) && finite(vector.y) && finite(vector.z);
}

double clamp_moment(double moment, double limit) {
    return std::clamp(moment, -limit, limit);
}

double wrap_angle(double radians) {
    return std::remainder(radians, 2.0 * std::acos(-1.0));
}

Vector3D assign_vector(const std::array<double, 3>& values) {
    return {values[0], values[1], values[2]};
}

std::array<double, 3> vector_values(const Vector3D& vector) {
    return {vector.x, vector.y, vector.z};
}

constexpr double pi_value() {
    return 3.14159265358979323846;
}

bool solve_spd_ldlt(std::size_t n,
                    const std::array<std::array<double, max_mixer_actuators>, max_mixer_actuators>& a,
                    const std::array<double, max_mixer_actuators>& b,
                    std::array<double, max_mixer_actuators>& x) {
    if (n == 0U || n > max_mixer_actuators) return false;
    std::array<std::array<double, max_mixer_actuators>, max_mixer_actuators> l{};
    std::array<double, max_mixer_actuators> d{};
    for (std::size_t i = 0U; i < n; ++i) {
        l[i][i] = 1.0;
        for (std::size_t j = 0U; j < i; ++j) {
            double sum = a[i][j];
            for (std::size_t k = 0U; k < j; ++k) {
                sum -= l[i][k] * l[j][k] * d[k];
            }
            if (!finite(d[j]) || std::abs(d[j]) <= 1e-18) return false;
            l[i][j] = sum / d[j];
        }
        double diag = a[i][i];
        for (std::size_t k = 0U; k < i; ++k) {
            diag -= l[i][k] * l[i][k] * d[k];
        }
        if (!finite(diag) || diag <= 1e-18) return false;
        d[i] = diag;
    }

    std::array<double, max_mixer_actuators> y{};
    for (std::size_t i = 0U; i < n; ++i) {
        double sum = b[i];
        for (std::size_t j = 0U; j < i; ++j) {
            sum -= l[i][j] * y[j];
        }
        y[i] = sum;
    }
    for (std::size_t i = n; i-- > 0U;) {
        double sum = y[i] / d[i];
        for (std::size_t j = i + 1U; j < n; ++j) {
            sum -= l[j][i] * x[j];
        }
        if (!finite(sum)) return false;
        x[i] = sum;
    }
    return true;
}

std::array<double, virtual_control_axes> to_array(const VirtualControlCommand& v) {
    return {v.roll_moment_nm, v.pitch_moment_nm, v.yaw_moment_nm, v.collective_thrust_n};
}

VirtualControlCommand to_virtual_command(const std::array<double, virtual_control_axes>& arr) {
    return {arr[0], arr[1], arr[2], arr[3]};
}

bool configure_multirotor_ring(MixerConfig& cfg,
                               std::size_t count,
                               double arm_length_m,
                               double max_thrust_per_motor_n,
                               double max_yaw_torque_per_motor_nm,
                               const std::array<double, max_mixer_actuators>& angles_rad,
                               const std::array<double, max_mixer_actuators>& yaw_signs) {
    if (count == 0U || count > max_mixer_actuators ||
        !finite(arm_length_m) || arm_length_m <= 0.0 ||
        !finite(max_thrust_per_motor_n) || max_thrust_per_motor_n <= 0.0 ||
        !finite(max_yaw_torque_per_motor_nm) || max_yaw_torque_per_motor_nm < 0.0) {
        return false;
    }
    cfg = MixerConfig{};
    cfg.actuator_count = count;
    for (std::size_t i = 0U; i < count; ++i) {
        // Angle 0 is +X (nose), +90 deg is +Y (right wing).
        // Upward thrust (+T) at (x, y) produces roll = -y * T, pitch = +x * T.
        const double x_pos = arm_length_m * std::cos(angles_rad[i]);
        const double y_pos = arm_length_m * std::sin(angles_rad[i]);
        cfg.effectiveness[0][i] = -y_pos * max_thrust_per_motor_n;
        cfg.effectiveness[1][i] = x_pos * max_thrust_per_motor_n;
        cfg.effectiveness[2][i] = yaw_signs[i] * max_yaw_torque_per_motor_nm;
        cfg.effectiveness[3][i] = max_thrust_per_motor_n;
        cfg.min_command[i] = 0.0;
        cfg.max_command[i] = 1.0;
        cfg.actuator_weights[i] = 1.0;
    }
    return true;
}
}

bool ControlMixer::configure(const MixerConfig& config) {
    configured_ = false;
    if (config.actuator_count == 0U || config.actuator_count > max_mixer_actuators ||
        !finite(config.damping_lambda) || config.damping_lambda <= 0.0 ||
        !finite(config.damage_health_threshold) ||
        config.damage_health_threshold <= 0.0 || config.damage_health_threshold > 1.0) {
        return false;
    }
    for (std::size_t axis = 0U; axis < virtual_control_axes; ++axis) {
        if (!finite(config.nominal_axis_weights[axis]) || config.nominal_axis_weights[axis] < 0.0 ||
            !finite(config.damaged_axis_weights[axis]) || config.damaged_axis_weights[axis] < 0.0) {
            return false;
        }
        for (std::size_t i = 0U; i < config.actuator_count; ++i) {
            if (!finite(config.effectiveness[axis][i])) return false;
        }
    }
    for (std::size_t i = 0U; i < config.actuator_count; ++i) {
        if (!finite(config.min_command[i]) || !finite(config.max_command[i]) ||
            config.min_command[i] > config.max_command[i] ||
            !finite(config.actuator_weights[i]) || config.actuator_weights[i] <= 0.0) {
            return false;
        }
    }
    config_ = config;
    health_.fill(1.0);
    configured_ = true;
    return true;
}

bool ControlMixer::configure_quad_x(double arm_length_m, double max_thrust_per_motor_n,
                                    double max_yaw_torque_per_motor_nm) {
    const double q = pi_value() / 4.0;
    // PX4-style Quad-X: 0=FR(+45 deg, CCW), 1=RL(-135 deg, CCW), 2=FL(-45 deg, CW), 3=RR(+135 deg, CW)
    const std::array<double, max_mixer_actuators> angles{q, -3.0 * q, -q, 3.0 * q, 0.0, 0.0, 0.0, 0.0};
    const std::array<double, max_mixer_actuators> yaw_signs{1.0, 1.0, -1.0, -1.0, 0.0, 0.0, 0.0, 0.0};
    MixerConfig cfg;
    if (!configure_multirotor_ring(cfg, 4U, arm_length_m, max_thrust_per_motor_n,
                                   max_yaw_torque_per_motor_nm, angles, yaw_signs)) {
        return false;
    }
    return configure(cfg);
}

bool ControlMixer::configure_hexa_x(double arm_length_m, double max_thrust_per_motor_n,
                                    double max_yaw_torque_per_motor_nm) {
    const double d = pi_value() / 6.0;
    const std::array<double, max_mixer_actuators> angles{
        d, 5.0 * d, -5.0 * d, -d, pi_value() * 0.5, -pi_value() * 0.5, 0.0, 0.0
    };
    const std::array<double, max_mixer_actuators> yaw_signs{1.0, -1.0, 1.0, -1.0, -1.0, 1.0, 0.0, 0.0};
    MixerConfig cfg;
    if (!configure_multirotor_ring(cfg, 6U, arm_length_m, max_thrust_per_motor_n,
                                   max_yaw_torque_per_motor_nm, angles, yaw_signs)) {
        return false;
    }
    return configure(cfg);
}

bool ControlMixer::configure_octo_x(double arm_length_m, double max_thrust_per_motor_n,
                                    double max_yaw_torque_per_motor_nm) {
    std::array<double, max_mixer_actuators> angles{};
    std::array<double, max_mixer_actuators> yaw_signs{};
    const double step = 2.0 * pi_value() / 8.0;
    for (std::size_t i = 0U; i < 8U; ++i) {
        angles[i] = (static_cast<double>(i) + 0.5) * step;
        yaw_signs[i] = (i % 2U == 0U) ? 1.0 : -1.0;
    }
    MixerConfig cfg;
    if (!configure_multirotor_ring(cfg, 8U, arm_length_m, max_thrust_per_motor_n,
                                   max_yaw_torque_per_motor_nm, angles, yaw_signs)) {
        return false;
    }
    return configure(cfg);
}

bool ControlMixer::set_actuator_health(std::size_t index, double health_fraction) {
    if (!configured_ || index >= config_.actuator_count ||
        !finite(health_fraction) || health_fraction < 0.0 || health_fraction > 1.0) {
        return false;
    }
    health_[index] = health_fraction;
    return true;
}

bool ControlMixer::set_health_mask(std::uint8_t healthy_mask) {
    if (!configured_) return false;
    for (std::size_t i = 0U; i < config_.actuator_count; ++i) {
        health_[i] = ((healthy_mask & (std::uint8_t{1U} << i)) != 0U) ? 1.0 : 0.0;
    }
    return true;
}

double ControlMixer::actuator_health(std::size_t index) const {
    if (!configured_ || index >= config_.actuator_count) return 0.0;
    return health_[index];
}

std::size_t ControlMixer::healthy_count() const {
    if (!configured_) return 0U;
    std::size_t count = 0U;
    for (std::size_t i = 0U; i < config_.actuator_count; ++i) {
        if (health_[i] >= config_.damage_health_threshold) ++count;
    }
    return count;
}

bool ControlMixer::allocate(const VirtualControlCommand& desired,
                            MixerAllocationResult& result) const {
    result = MixerAllocationResult{};
    if (!configured_ ||
        !finite(desired.roll_moment_nm) || !finite(desired.pitch_moment_nm) ||
        !finite(desired.yaw_moment_nm) || !finite(desired.collective_thrust_n)) {
        return false;
    }

    const std::size_t n = config_.actuator_count;
    result.actuator_count = n;

    std::array<bool, max_mixer_actuators> active{};
    std::array<bool, max_mixer_actuators> fixed{};
    std::array<double, max_mixer_actuators> u{};
    std::array<std::array<double, max_mixer_actuators>, virtual_control_axes> b_eff{};
    bool battle_damaged = false;

    for (std::size_t i = 0U; i < n; ++i) {
        const double h = health_[i];
        if (h < config_.damage_health_threshold) {
            battle_damaged = true;
            result.damaged_mask |= static_cast<std::uint8_t>(std::uint8_t{1U} << i);
        } else {
            ++result.healthy_actuator_count;
        }
        if (h > 1e-6) {
            active[i] = true;
            for (std::size_t axis = 0U; axis < virtual_control_axes; ++axis) {
                b_eff[axis][i] = config_.effectiveness[axis][i] * h;
            }
        } else {
            active[i] = false;
            fixed[i] = true;
            u[i] = std::clamp(0.0, config_.min_command[i], config_.max_command[i]);
        }
    }

    const auto& axis_weights = battle_damaged ? config_.damaged_axis_weights
                                              : config_.nominal_axis_weights;
    const auto v_target = to_array(desired);
    const std::size_t max_iterations = n + 2U;

    for (std::size_t iter = 0U; iter < max_iterations; ++iter) {
        std::array<std::size_t, max_mixer_actuators> free_indices{};
        std::size_t free_count = 0U;
        for (std::size_t i = 0U; i < n; ++i) {
            if (active[i] && !fixed[i]) {
                free_indices[free_count++] = i;
            }
        }
        if (free_count == 0U) break;

        result.solve_iterations = static_cast<std::uint8_t>(iter + 1U);

        std::array<double, virtual_control_axes> v_rem = v_target;
        for (std::size_t i = 0U; i < n; ++i) {
            if (fixed[i] && active[i]) {
                for (std::size_t axis = 0U; axis < virtual_control_axes; ++axis) {
                    v_rem[axis] -= b_eff[axis][i] * u[i];
                }
            }
        }

        std::array<std::array<double, max_mixer_actuators>, max_mixer_actuators> normal_a{};
        std::array<double, max_mixer_actuators> normal_b{};
        for (std::size_t r = 0U; r < free_count; ++r) {
            const std::size_t ir = free_indices[r];
            double rhs = 0.0;
            for (std::size_t axis = 0U; axis < virtual_control_axes; ++axis) {
                rhs += b_eff[axis][ir] * axis_weights[axis] * v_rem[axis];
            }
            normal_b[r] = rhs;
            for (std::size_t c = r; c < free_count; ++c) {
                const std::size_t ic = free_indices[c];
                double dot = 0.0;
                for (std::size_t axis = 0U; axis < virtual_control_axes; ++axis) {
                    dot += b_eff[axis][ir] * axis_weights[axis] * b_eff[axis][ic];
                }
                if (r == c) {
                    dot += config_.damping_lambda * config_.actuator_weights[ir];
                }
                normal_a[r][c] = dot;
                normal_a[c][r] = dot;
            }
        }

        std::array<double, max_mixer_actuators> free_u{};
        if (!solve_spd_ldlt(free_count, normal_a, normal_b, free_u)) {
            return false;
        }

        // Check worst saturation violation so active-set clamping is exact.
        std::size_t worst_idx = max_mixer_actuators;
        double worst_violation = 0.0;
        double clamped_value = 0.0;
        for (std::size_t r = 0U; r < free_count; ++r) {
            const std::size_t i = free_indices[r];
            const double val = free_u[r];
            if (val < config_.min_command[i]) {
                const double viol = config_.min_command[i] - val;
                if (viol > worst_violation) {
                    worst_violation = viol;
                    worst_idx = i;
                    clamped_value = config_.min_command[i];
                }
            } else if (val > config_.max_command[i]) {
                const double viol = val - config_.max_command[i];
                if (viol > worst_violation) {
                    worst_violation = viol;
                    worst_idx = i;
                    clamped_value = config_.max_command[i];
                }
            }
            u[i] = std::clamp(val, config_.min_command[i], config_.max_command[i]);
        }

        if (worst_idx == max_mixer_actuators || worst_violation <= 1e-9) {
            break;
        }
        fixed[worst_idx] = true;
        u[worst_idx] = clamped_value;
        result.saturated_mask |= static_cast<std::uint8_t>(std::uint8_t{1U} << worst_idx);
    }

    std::array<double, virtual_control_axes> achieved{};
    for (std::size_t i = 0U; i < n; ++i) {
        result.commands[i] = u[i];
        if (active[i]) {
            if (u[i] <= config_.min_command[i] + 1e-9 || u[i] >= config_.max_command[i] - 1e-9) {
                result.saturated_mask |= static_cast<std::uint8_t>(std::uint8_t{1U} << i);
            }
            for (std::size_t axis = 0U; axis < virtual_control_axes; ++axis) {
                achieved[axis] += b_eff[axis][i] * u[i];
            }
        }
    }
    result.achieved_control = to_virtual_command(achieved);

    const double roll_err = std::abs(achieved[0] - v_target[0]);
    const double pitch_err = std::abs(achieved[1] - v_target[1]);
    const double yaw_err = std::abs(achieved[2] - v_target[2]);
    const double roll_tol = std::max(0.05, 0.05 * std::abs(v_target[0]));
    const double pitch_tol = std::max(0.05, 0.05 * std::abs(v_target[1]));
    result.roll_pitch_preserved = (roll_err <= roll_tol) && (pitch_err <= pitch_tol);
    result.yaw_authority_shed = battle_damaged && (yaw_err > 1e-2 || result.healthy_actuator_count < 4U);
    result.valid = true;
    return true;
}

ControlOutputs ControlAllocation::allocate_controls(double r,double p,double y,double t) const {
 if(!std::isfinite(r)||!std::isfinite(p)||!std::isfinite(y)||!std::isfinite(t))return {};
 return {std::clamp(r,-1.0,1.0),std::clamp(p,-1.0,1.0),std::clamp(y,-1.0,1.0),std::clamp(t,0.0,1.0)};
}

bool ControlAllocation::allocate_surfaces(const Vector3D& moment,
                                          const Vector3D& authority,
                                          double throttle,
                                          SurfaceControlCommands& commands) const {
    commands = SurfaceControlCommands{};
    if (!finite_vector(moment) || !finite_vector(authority) ||
        authority.x <= 0.0 || authority.y <= 0.0 || authority.z <= 0.0 ||
        !finite(throttle) || throttle < 0.0 || throttle > 1.0) {
        return false;
    }
    const double roll = std::clamp(moment.x / authority.x, -1.0, 1.0);
    const double pitch = std::clamp(moment.y / authority.y, -1.0, 1.0);
    commands.left_elevon = std::clamp(pitch + roll, -1.0, 1.0);
    commands.right_elevon = std::clamp(pitch - roll, -1.0, 1.0);
    commands.rudder = std::clamp(moment.z / authority.z, -1.0, 1.0);
    commands.throttle_fraction = throttle;
    return true;
}

Vector3D ControlAllocation::reconstruct_virtual_moment(
    const SurfaceControlCommands& commands, const Vector3D& authority) const {
    if (!finite(commands.left_elevon) || !finite(commands.right_elevon) ||
        !finite(commands.rudder) || !finite_vector(authority) ||
        authority.x <= 0.0 || authority.y <= 0.0 || authority.z <= 0.0) {
        return {};
    }
    return {
        (commands.left_elevon - commands.right_elevon) * 0.5 * authority.x,
        (commands.left_elevon + commands.right_elevon) * 0.5 * authority.y,
        std::clamp(commands.rudder, -1.0, 1.0) * authority.z
    };
}

bool VirtualPidController::configure(const PidGains& roll, const PidGains& pitch,
                                     const PidGains& yaw, double maximum_moment,
                                     double integral_limit) {
    const std::array<PidGains, 3> gains{roll, pitch, yaw};
    for (const auto& gain : gains) {
        if (!finite(gain.proportional) || !finite(gain.integral) ||
            !finite(gain.derivative) || gain.proportional < 0.0 ||
            gain.integral < 0.0 || gain.derivative < 0.0) {
            configured_ = false;
            return false;
        }
    }
    if (!finite(maximum_moment) || maximum_moment <= 0.0 ||
        !finite(integral_limit) || integral_limit < 0.0) {
        configured_ = false;
        return false;
    }
    gains_ = gains;
    maximum_moment_nm_ = maximum_moment;
    integral_limit_ = integral_limit;
    configured_ = true;
    reset();
    return true;
}

void VirtualPidController::reset() {
    integral_error_ = {};
}

bool VirtualPidController::update(const EulerAngles& desired, const EulerAngles& measured,
                                  const Vector3D& rates, double dt,
                                  Vector3D& command) {
    command = {};
    if (!configured_ || !finite_angles(desired) || !finite_angles(measured) ||
        !finite_vector(rates) || !finite(dt) || dt <= 0.0 || dt > 0.1) {
        return false;
    }
    const std::array<double, 3> errors{
        wrap_angle(desired.roll_rad - measured.roll_rad),
        wrap_angle(desired.pitch_rad - measured.pitch_rad),
        wrap_angle(desired.yaw_rad - measured.yaw_rad)
    };
    const auto rate_values = vector_values(rates);
    auto integrals = vector_values(integral_error_);
    std::array<double, 3> moments{};
    for (std::size_t axis = 0U; axis < errors.size(); ++axis) {
        integrals[axis] = std::clamp(integrals[axis] + errors[axis] * dt,
                                     -integral_limit_, integral_limit_);
        const auto& gain = gains_[axis];
        moments[axis] = clamp_moment(
            gain.proportional * errors[axis] + gain.integral * integrals[axis] -
            gain.derivative * rate_values[axis], maximum_moment_nm_);
    }
    integral_error_ = assign_vector(integrals);
    command = assign_vector(moments);
    return true;
}

bool VirtualLqrController::configure(const std::array<double, 18>& gains,
                                     double maximum_moment) {
    if (!std::all_of(gains.begin(), gains.end(), [](double value) { return finite(value); }) ||
        !finite(maximum_moment) || maximum_moment <= 0.0) {
        configured_ = false;
        return false;
    }
    gains_ = gains;
    maximum_moment_nm_ = maximum_moment;
    configured_ = true;
    return true;
}

bool VirtualLqrController::update(const EulerAngles& desired, const EulerAngles& measured,
                                  const Vector3D& rates, Vector3D& command) const {
    command = {};
    if (!configured_ || !finite_angles(desired) || !finite_angles(measured) ||
        !finite_vector(rates)) {
        return false;
    }
    const std::array<double, 6> state{
        wrap_angle(measured.roll_rad - desired.roll_rad),
        wrap_angle(measured.pitch_rad - desired.pitch_rad),
        wrap_angle(measured.yaw_rad - desired.yaw_rad),
        rates.x, rates.y, rates.z
    };
    std::array<double, 3> moments{};
    for (std::size_t axis = 0U; axis < moments.size(); ++axis) {
        double feedback = 0.0;
        for (std::size_t state_index = 0U; state_index < state.size(); ++state_index) {
            feedback += gains_[axis * state.size() + state_index] * state[state_index];
        }
        moments[axis] = clamp_moment(-feedback, maximum_moment_nm_);
    }
    command = assign_vector(moments);
    return true;
}
}
