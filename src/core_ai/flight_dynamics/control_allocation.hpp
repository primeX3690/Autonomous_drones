#ifndef CONTROL_ALLOCATION_HPP
#define CONTROL_ALLOCATION_HPP
#include "core_ai/flight_dynamics/six_dof.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
namespace CoreAI {
inline constexpr std::size_t max_mixer_actuators = 8U;
inline constexpr std::size_t virtual_control_axes = 4U;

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

struct VirtualControlCommand {
    double roll_moment_nm{0.0};
    double pitch_moment_nm{0.0};
    double yaw_moment_nm{0.0};
    double collective_thrust_n{0.0};
};

struct MixerConfig {
    std::size_t actuator_count{4U};
    // Effectiveness matrix B (4 x N): rows are [roll_nm, pitch_nm, yaw_nm, thrust_n].
    std::array<std::array<double, max_mixer_actuators>, virtual_control_axes> effectiveness{};
    std::array<double, max_mixer_actuators> min_command{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<double, max_mixer_actuators> max_command{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    std::array<double, max_mixer_actuators> actuator_weights{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    // Axis priority weights [roll, pitch, yaw, thrust].
    std::array<double, virtual_control_axes> nominal_axis_weights{100.0, 100.0, 25.0, 100.0};
    // Under battle damage, sacrifice yaw authority to preserve roll/pitch/thrust stability.
    std::array<double, virtual_control_axes> damaged_axis_weights{1000.0, 1000.0, 0.05, 1000.0};
    double damping_lambda{1e-6};
    double damage_health_threshold{0.999};
};

struct MixerAllocationResult {
    std::array<double, max_mixer_actuators> commands{};
    VirtualControlCommand achieved_control{};
    std::size_t actuator_count{0U};
    std::size_t healthy_actuator_count{0U};
    std::uint8_t saturated_mask{0U};
    std::uint8_t damaged_mask{0U};
    std::uint8_t solve_iterations{0U};
    bool yaw_authority_shed{false};
    bool roll_pitch_preserved{false};
    bool valid{false};
};

// Real-time Weighted Pseudo-Inverse Control Allocation (WPCA) mixer with
// active-set saturation redistribution and battle-damage yaw shedding.
class ControlMixer {
public:
    bool configure(const MixerConfig& config);
    bool configure_quad_x(double arm_length_m, double max_thrust_per_motor_n,
                          double max_yaw_torque_per_motor_nm);
    bool configure_hexa_x(double arm_length_m, double max_thrust_per_motor_n,
                          double max_yaw_torque_per_motor_nm);
    bool configure_octo_x(double arm_length_m, double max_thrust_per_motor_n,
                          double max_yaw_torque_per_motor_nm);

    bool set_actuator_health(std::size_t index, double health_fraction);
    bool set_health_mask(std::uint8_t healthy_mask);
    double actuator_health(std::size_t index) const;
    std::size_t healthy_count() const;
    std::size_t actuator_count() const { return config_.actuator_count; }
    bool configured() const { return configured_; }

    bool allocate(const VirtualControlCommand& desired,
                  MixerAllocationResult& result) const;

private:
    MixerConfig config_{};
    std::array<double, max_mixer_actuators> health_{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    bool configured_{false};
};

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
