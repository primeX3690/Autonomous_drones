#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/decision_engine/state_machine.hpp"
#include <cassert>
int main(){
 CoreAI::FlightStateMachine f;
 assert(f.get_current_state()==CoreAI::FlightState::STANDBY);
 assert(f.set_state(CoreAI::FlightState::SIMULATION));
 assert(!f.set_state(CoreAI::FlightState::MAINTENANCE));
 assert(f.set_state(CoreAI::FlightState::DEGRADED));
 assert(f.set_state(CoreAI::FlightState::SAFE_HOLD));
 assert(!f.set_state(CoreAI::FlightState::SIMULATION));
 assert(f.set_state(CoreAI::FlightState::MAINTENANCE));
 assert(f.set_state(CoreAI::FlightState::STANDBY));
}
