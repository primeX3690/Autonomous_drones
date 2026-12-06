#ifndef SIX_DOF_HPP
#define SIX_DOF_HPP
namespace CoreAI {
struct Vector3D { double x{0}, y{0}, z{0}; };
struct Quaternion { double w{1}, x{0}, y{0}, z{0}; };
struct InertiaTensor { double ixx{1200}, iyy{1500}, izz{1800}, ixz{0}; };
struct AircraftState {
    Vector3D position_ned_m{}, velocity_body_m_s{}, angular_rates_body_rad_s{};
    Quaternion attitude_body_to_ned{};
    Vector3D angular_acceleration_body_rad_s2{};
};
struct SimulationParameters {
    double mass_kg{25.0};
    InertiaTensor inertia{};
    Vector3D gravity_ned_m_s2{0,0,9.80665};
    double air_density_kg_m3{1.225};
    double reference_area_m2{0.0};
    double zero_lift_drag_coefficient{0.0};
    double lift_curve_slope_per_rad{0.0};
    double maximum_lift_coefficient{1.5};
    double reference_span_m{1.0};
    double reference_chord_m{1.0};
    double roll_moment_coefficient_per_rad{0.0};
    double pitch_moment_coefficient_per_rad{0.0};
    double yaw_moment_coefficient_per_rad{0.0};
};
class SixDOFSimulator {
public:
    bool configure(const SimulationParameters& p);
    void init();
    bool set_state(const AircraftState& s);
    bool set_wind_velocity_ned_m_s(const Vector3D& velocity);
    bool update_dynamics(const Vector3D& force_body_n, const Vector3D& moment_body_nm, double dt_seconds);
    const AircraftState& get_state() const { return state_; }
private:
    SimulationParameters params_{};
    AircraftState state_{};
    Vector3D wind_velocity_ned_m_s_{};
    bool configured_{false};
};
}
#endif
