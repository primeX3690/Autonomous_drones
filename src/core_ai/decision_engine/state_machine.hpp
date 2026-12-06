#ifndef STATE_MACHINE_HPP
#define STATE_MACHINE_HPP
namespace CoreAI {
enum class FlightState { STANDBY, SIMULATION, DEGRADED, SAFE_HOLD, MAINTENANCE };
class FlightStateMachine {
public: bool set_state(FlightState state); FlightState get_current_state() const{return current_state_;} void update(){}
private: FlightState current_state_{FlightState::STANDBY};
};
}
#endif
