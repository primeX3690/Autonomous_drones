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
