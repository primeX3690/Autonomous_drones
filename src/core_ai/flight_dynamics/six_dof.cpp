#include "core_ai/flight_dynamics/six_dof.hpp"
#include <cmath>
#include <algorithm>
namespace CoreAI {
namespace {
bool finite(double x){ return std::isfinite(x); }
Vector3D add(Vector3D a,Vector3D b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
Vector3D sub(Vector3D a,Vector3D b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
Vector3D mul(Vector3D a,double s){return {a.x*s,a.y*s,a.z*s};}
Vector3D cross(Vector3D a,Vector3D b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
Quaternion normalize(Quaternion q){
 const double n=std::sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
 if(!(n>1e-12)||!finite(n)) return {NAN,NAN,NAN,NAN};
 return {q.w/n,q.x/n,q.y/n,q.z/n};
}
Vector3D rotate(Quaternion q,Vector3D v){
 q=normalize(q); Vector3D u{q.x,q.y,q.z};
 return add(v,add(mul(cross(u,v),2*q.w),mul(cross(u,cross(u,v)),2)));
}
struct AerodynamicLoads {
 Vector3D force_body_n{};
 Vector3D moment_body_nm{};
};
AerodynamicLoads aerodynamic_loads(const SimulationParameters& params, Vector3D air_velocity) {
 const double speed_squared=air_velocity.x*air_velocity.x+
                            air_velocity.y*air_velocity.y+
                            air_velocity.z*air_velocity.z;
 if(params.reference_area_m2<=0.0||speed_squared<=1e-12)return {};
 const double speed=std::sqrt(speed_squared);
 const double dynamic_pressure=0.5*params.air_density_kg_m3*speed_squared;
 const double drag=dynamic_pressure*params.reference_area_m2*
                   params.zero_lift_drag_coefficient;
 const double alpha=std::atan2(air_velocity.z,air_velocity.x);
 const double lift_coefficient=std::clamp(params.lift_curve_slope_per_rad*alpha,
                                          -params.maximum_lift_coefficient,
                                          params.maximum_lift_coefficient);
 const double lift=dynamic_pressure*params.reference_area_m2*lift_coefficient;
 const double beta=std::atan2(air_velocity.y,
                              std::hypot(air_velocity.x,air_velocity.z));
 return {
  {-drag*air_velocity.x/speed+lift*std::sin(alpha),
   -drag*air_velocity.y/speed,
   -drag*air_velocity.z/speed-lift*std::cos(alpha)},
  {dynamic_pressure*params.reference_area_m2*params.reference_span_m*
       params.roll_moment_coefficient_per_rad*beta,
   dynamic_pressure*params.reference_area_m2*params.reference_chord_m*
       params.pitch_moment_coefficient_per_rad*alpha,
   dynamic_pressure*params.reference_area_m2*params.reference_span_m*
       params.yaw_moment_coefficient_per_rad*beta}
 };
}
}
bool SixDOFSimulator::configure(const SimulationParameters& p){
 configured_=false;
 const double det=p.inertia.ixx*p.inertia.izz-p.inertia.ixz*p.inertia.ixz;
 if(!finite(p.mass_kg)||p.mass_kg<=0||p.inertia.ixx<=0||p.inertia.iyy<=0||p.inertia.izz<=0||
 !finite(p.inertia.ixx)||!finite(p.inertia.iyy)||!finite(p.inertia.izz)||!finite(p.inertia.ixz)||!finite(det)||det<=1e-9||
 !finite(p.gravity_ned_m_s2.x)||!finite(p.gravity_ned_m_s2.y)||!finite(p.gravity_ned_m_s2.z)||
 !finite(p.air_density_kg_m3)||p.air_density_kg_m3<=0.0||
 !finite(p.reference_area_m2)||p.reference_area_m2<0.0||
 !finite(p.zero_lift_drag_coefficient)||p.zero_lift_drag_coefficient<0.0||
 !finite(p.lift_curve_slope_per_rad)||p.lift_curve_slope_per_rad<0.0||
 !finite(p.maximum_lift_coefficient)||p.maximum_lift_coefficient<=0.0||
 !finite(p.reference_span_m)||p.reference_span_m<=0.0||
 !finite(p.reference_chord_m)||p.reference_chord_m<=0.0||
 !finite(p.roll_moment_coefficient_per_rad)||
 !finite(p.pitch_moment_coefficient_per_rad)||
 !finite(p.yaw_moment_coefficient_per_rad)) return false;
 params_=p; configured_=true; return true;
}
void SixDOFSimulator::init(){state_=AircraftState{};wind_velocity_ned_m_s_={};}
bool SixDOFSimulator::set_state(const AircraftState& s){
 const double qn=s.attitude_body_to_ned.w*s.attitude_body_to_ned.w+s.attitude_body_to_ned.x*s.attitude_body_to_ned.x+s.attitude_body_to_ned.y*s.attitude_body_to_ned.y+s.attitude_body_to_ned.z*s.attitude_body_to_ned.z;
 if(!finite(qn)||qn<1e-12||
    !finite(s.position_ned_m.x)||!finite(s.position_ned_m.y)||!finite(s.position_ned_m.z)||
    !finite(s.velocity_body_m_s.x)||!finite(s.velocity_body_m_s.y)||!finite(s.velocity_body_m_s.z)||
    !finite(s.angular_rates_body_rad_s.x)||!finite(s.angular_rates_body_rad_s.y)||!finite(s.angular_rates_body_rad_s.z)) return false;
 state_=s; state_.attitude_body_to_ned=normalize(s.attitude_body_to_ned); return true;
}
bool SixDOFSimulator::set_wind_velocity_ned_m_s(const Vector3D& velocity){
 if(!finite(velocity.x)||!finite(velocity.y)||!finite(velocity.z))return false;
 wind_velocity_ned_m_s_=velocity;
 return true;
}
bool SixDOFSimulator::update_dynamics(const Vector3D& f,const Vector3D& m,double dt){
 if(!configured_||!finite(dt)||dt<=0||dt>0.02||!finite(f.x)||!finite(f.y)||!finite(f.z)||!finite(m.x)||!finite(m.y)||!finite(m.z)) return false;
 AircraftState next=state_;
 const auto w=state_.angular_rates_body_rad_s;
 const Vector3D iw{params_.inertia.ixx*w.x-params_.inertia.ixz*w.z,
                   params_.inertia.iyy*w.y,
                   params_.inertia.izz*w.z-params_.inertia.ixz*w.x};
 const Vector3D gyro=cross(w,iw);
 const Quaternion attitude=state_.attitude_body_to_ned;
 const Quaternion ned_to_body{attitude.w,-attitude.x,-attitude.y,-attitude.z};
 const Vector3D wind_body=rotate(ned_to_body,wind_velocity_ned_m_s_);
 const AerodynamicLoads aero=aerodynamic_loads(
     params_,sub(state_.velocity_body_m_s,wind_body));
 const Vector3D combined_moment=add(m,aero.moment_body_nm);
 const double rx=combined_moment.x-gyro.x, ry=combined_moment.y-gyro.y,
              rz=combined_moment.z-gyro.z;
 const double det=params_.inertia.ixx*params_.inertia.izz-params_.inertia.ixz*params_.inertia.ixz;
 const Vector3D alpha{(rx*params_.inertia.izz+params_.inertia.ixz*rz)/det,
                      ry/params_.inertia.iyy,
                      (params_.inertia.ixz*rx+params_.inertia.ixx*rz)/det};
 next.angular_acceleration_body_rad_s2=alpha;
 next.angular_rates_body_rad_s=add(w,mul(alpha,dt));
 const Quaternion q=state_.attitude_body_to_ned;
 Quaternion omega{0,next.angular_rates_body_rad_s.x,next.angular_rates_body_rad_s.y,next.angular_rates_body_rad_s.z};
 Quaternion qdot{
  -0.5*(q.x*omega.x+q.y*omega.y+q.z*omega.z),
   0.5*(q.w*omega.x+q.y*omega.z-q.z*omega.y),
   0.5*(q.w*omega.y+q.z*omega.x-q.x*omega.z),
   0.5*(q.w*omega.z+q.x*omega.y-q.y*omega.x)};
 next.attitude_body_to_ned=normalize({q.w+qdot.w*dt,q.x+qdot.x*dt,q.y+qdot.y*dt,q.z+qdot.z*dt});
 const Vector3D total_force_body=add(f,aero.force_body_n);
 const Vector3D accel_ned=add(rotate(next.attitude_body_to_ned,
                                     mul(total_force_body,1.0/params_.mass_kg)),
                              params_.gravity_ned_m_s2);
 // Old body velocity must be resolved with the OLD attitude; using the new one
 // drags the velocity vector around with the airframe.
 const Vector3D v0=rotate(state_.attitude_body_to_ned,state_.velocity_body_m_s);
 const Vector3D v1=add(v0,mul(accel_ned,dt));
 next.position_ned_m=add(state_.position_ned_m,mul(add(v0,v1),0.5*dt));
 next.velocity_body_m_s=rotate({next.attitude_body_to_ned.w,-next.attitude_body_to_ned.x,-next.attitude_body_to_ned.y,-next.attitude_body_to_ned.z},v1);
 if(!finite(next.position_ned_m.x)||!finite(next.position_ned_m.y)||!finite(next.position_ned_m.z)||
    !finite(next.velocity_body_m_s.x)||!finite(next.velocity_body_m_s.y)||!finite(next.velocity_body_m_s.z)||
    !finite(next.angular_rates_body_rad_s.x)||!finite(next.angular_rates_body_rad_s.y)||!finite(next.angular_rates_body_rad_s.z)||
    !finite(next.attitude_body_to_ned.w)||!finite(next.attitude_body_to_ned.x)||
    !finite(next.attitude_body_to_ned.y)||!finite(next.attitude_body_to_ned.z)) return false;
 state_=next;
 return true;
}
}
