#include "core_ai/speed_profiler/throttle_profiler.hpp"
#include <algorithm>
#include <cmath>
namespace CoreAI {
void SpeedThrottleProfiler::init(){profile_=0.0;}
bool SpeedThrottleProfiler::update_throttle_profile(FlightMode mode,double speed,double energy,double& out){
 if(!std::isfinite(speed)||!std::isfinite(energy)||speed<0||energy<0||energy>1)return false;
 switch(mode){
 case FlightMode::GROUND_TEST:profile_=0.1;break;
 case FlightMode::CRUISE_SIMULATION:profile_=std::clamp(0.45+speed/200.0,0.0,0.75);break;
 case FlightMode::ENERGY_LIMITED_SIMULATION:profile_=std::min(0.5,energy);break;
 default:return false;
 }
 out=profile_;return true;
}
}
