#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/flight_dynamics/six_dof.hpp"
#include "core_ai/sensor_fusion/kalman_filter.hpp"
#include "research/research_suite.hpp"
#include <cassert>
#include <cmath>
int main(){
 CoreAI::SixDOFSimulator sim;sim.init();
 assert(!sim.update_dynamics({0,0,0},{0,0,0},0.01));
 assert(sim.configure({25.0,{10,12,14,0},{0,0,9.80665}}));
 assert(sim.update_dynamics({0,0,0},{0,0,0},0.01));
 assert(std::abs(sim.get_state().position_ned_m.z-0.0004903325)<1e-7);
 assert(!sim.update_dynamics({0,0,0},{0,0,0},0.5));
 CoreAI::AircraftState invalid_state{}; invalid_state.attitude_body_to_ned={0,0,0,0};
 assert(!sim.set_state(invalid_state));
 assert(!sim.configure({0.0,{10,12,14,0},{0,0,9.80665}}));
 assert(!sim.update_dynamics({0,0,0},{0,0,0},0.01));
 CoreAI::KalmanFilter k;assert(k.init(0.01,0.1));double x=0;assert(k.update(5,&x));assert(x>0&&x<5);assert(!k.update(NAN));
 Research::AvionicsFaultMonitor av;auto f=av.evaluate({false,true,true,true,0.1});
 assert(f.health==Research::Health::Degraded);
 Research::CommunicationResilienceMonitor cm;auto l=cm.evaluate({-2,0.1,20,true});assert(l.quality_score>0&&l.quality_score<=1);
 auto unauth=cm.evaluate({20,0,10,false});assert(unauth.quality_score==0);
 Research::GnssDeniedDeadReckoner nav;assert(nav.reset({0,0,0},{0,0,0},1));
 assert(nav.update({0,0,-9.80665},{1,0,0,0},0.01,0.02));assert(nav.estimate().uncertainty_radius_m>1);
 assert(!nav.update({0,0,0},{0,0,0,0},0.01,0.02));
 Research::PassiveSensorQualityFusion fusion;
 Research::SensorObservation obs[]={{0.9,0.8,true},{0.2,0.5,true},{NAN,0.2,true}};
 auto pr=fusion.evaluate(obs,3);assert(pr.accepted==2&&pr.rejected==1);
 auto payload=Research::evaluate_payload_safety(true,true,false);assert(payload.interlock_active&&payload.requires_human_inspection);
 auto optical=Research::evaluate_optical_protection(120000,1);assert(optical.sensor_data_suppressed);
 auto thermal=Research::evaluate_thermal_health(95,1);assert(thermal.over_temperature);
 return 0;
}
