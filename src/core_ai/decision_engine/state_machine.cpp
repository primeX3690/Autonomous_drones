#include "core_ai/decision_engine/state_machine.hpp"
namespace CoreAI {
bool FlightStateMachine::set_state(FlightState next){
 const FlightState current=current_state_;
 bool allowed=false;
 switch(current){
 case FlightState::STANDBY:
  allowed=next==FlightState::SIMULATION||next==FlightState::MAINTENANCE||next==FlightState::SAFE_HOLD;break;
 case FlightState::SIMULATION:
  allowed=next==FlightState::DEGRADED||next==FlightState::SAFE_HOLD||next==FlightState::STANDBY;break;
 case FlightState::DEGRADED:
  allowed=next==FlightState::SAFE_HOLD||next==FlightState::MAINTENANCE||next==FlightState::STANDBY;break;
 case FlightState::SAFE_HOLD:
  allowed=next==FlightState::MAINTENANCE||next==FlightState::STANDBY;break;
 case FlightState::MAINTENANCE:
  allowed=next==FlightState::STANDBY;break;
 }
 if(allowed)current_state_=next;
 return allowed;
}
}
