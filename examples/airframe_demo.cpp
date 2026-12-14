// Usage: airframe_demo quad | fixed-wing
#include "core_ai/flight_dynamics/fault_tolerant_quad.hpp"
#include "core_ai/flight_dynamics/fixed_wing_uav.hpp"
#include <cstdio>

int main(int argc, char** argv) {
    CoreAI::Airframe a{};
    if (argc != 2 || !CoreAI::parse_airframe(argv[1], a)) {
        std::puts("usage: airframe_demo quad|fixed-wing");
        return 2;
    }
    const auto p = CoreAI::airframe_profile(a);
    std::printf("%s: %.0f kg, I = %.1f/%.1f/%.1f kg m^2, %zu actuators\n",
                p.name, p.mass_kg, p.ixx, p.iyy, p.izz, p.actuator_count);
    if (a == CoreAI::Airframe::QuadX25kg) {
        CoreAI::FaultTolerantQuad fc;
        return fc.configure() ? 0 : 1;
    }
    CoreAI::FixedWing::Autopilot ap;
    CoreAI::FixedWing::Sensed s{};
    s.tas = s.v_north = 200.0;
    s.altitude = 1500.0;
    CoreAI::FixedWing::Command c{};
    if (!ap.configure(0.0, 1500.0, 200.0) || !ap.step(s, 0.005, c)) return 1;
    std::printf("cruise command: throttle %.2f, elevons %.3f %.3f %.3f %.3f\n", c.throttle,
                c.surface[0], c.surface[1], c.surface[2], c.surface[3]);
    return 0;
}
