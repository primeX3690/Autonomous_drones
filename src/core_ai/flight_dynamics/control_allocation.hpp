#ifndef CONTROL_ALLOCATION_HPP
#define CONTROL_ALLOCATION_HPP
#include "core_ai/flight_dynamics/six_dof.hpp"
#include <array>
namespace CoreAI {
// Offline normalized mixer for simulation visualization only; never drives physical actuators.
struct ControlOutputs { double roll_channel{0},pitch_channel{0},yaw_channel{0},throttle_fraction{0}; };
struct SurfaceControlCommands {
    double left_elevon{0.0};
    double right_elevon{0.0};
    double rudder{0.0};
    double throttle_fraction{0.0};
};
struct EulerAngles { double roll_rad{0.0},pitch_rad{0.0},yaw_rad{0.0}; };
struct PidGains { double proportional{0.0},integral{0.0},derivative{0.0}; };
class ControlAllocation {
public:
    void init() {}
    ControlOutputs allocate_controls(double roll,double pitch,double yaw,double throttle) const;
    bool allocate_surfaces(const Vector3D& virtual_moment_nm,
                           const Vector3D& maximum_moment_nm,
                           double throttle_fraction,
                           SurfaceControlCommands& commands) const;
    Vector3D reconstruct_virtual_moment(const SurfaceControlCommands& commands,
                                        const Vector3D& maximum_moment_nm) const;
};

class VirtualPidController {
public:
    bool configure(const PidGains& roll, const PidGains& pitch, const PidGains& yaw,
                   double maximum_moment_nm, double integral_limit);
    void reset();
    bool update(const EulerAngles& desired, const EulerAngles& measured,
                const Vector3D& body_rates_rad_s, double dt_seconds,
                Vector3D& moment_command_nm);
private:
    std::array<PidGains, 3> gains_{};
    Vector3D integral_error_{};
    double maximum_moment_nm_{0.0};
    double integral_limit_{0.0};
    bool configured_{false};
};

class VirtualLqrController {
public:
    bool configure(const std::array<double, 18>& state_feedback_gains,
                   double maximum_moment_nm);
    bool update(const EulerAngles& desired, const EulerAngles& measured,
                const Vector3D& body_rates_rad_s, Vector3D& moment_command_nm) const;
private:
    std::array<double, 18> gains_{};
    double maximum_moment_nm_{0.0};
    bool configured_{false};
};
}
#endif
