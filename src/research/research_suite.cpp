#include "research/research_suite.hpp"
#include <algorithm>
#include <cmath>
namespace Research {
namespace {
bool finite(double x){return std::isfinite(x);}
Vec3 add(Vec3 a,Vec3 b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
Vec3 mul(Vec3 a,double s){return {a.x*s,a.y*s,a.z*s};}
Vec3 cross(Vec3 a,Vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
Vec3 rotate(Quaternion q,Vec3 v){
 double n=std::sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
 if(!(n>1e-12)||!finite(n))return {NAN,NAN,NAN};
 q={q.w/n,q.x/n,q.y/n,q.z/n}; Vec3 u{q.x,q.y,q.z};
 return add(v,add(mul(cross(u,v),2*q.w),mul(cross(u,cross(u,v)),2)));
}
}
FaultReport AvionicsFaultMonitor::evaluate(const FaultInputs& in) const {
 FaultReport r;
 if(!finite(in.sensor_age_s)||in.sensor_age_s<0){r.health=Health::Invalid;r.response=SafeResponse::HumanReview;r.summary="Invalid age value";return r;}
 if(!in.imu_fresh)r.fault_mask|=1u;
 if(!in.barometer_fresh)r.fault_mask|=2u;
 if(!in.actuator_feedback_consistent)r.fault_mask|=4u;
 if(!in.power_bus_healthy)r.fault_mask|=8u;
 if(in.sensor_age_s>0.5)r.fault_mask|=16u;
 if(!r.fault_mask){r.summary="Monitored avionics inputs nominal";return r;}
 r.health=(r.fault_mask&(4u|8u))?Health::Critical:Health::Degraded;
 r.response=r.health==Health::Critical?SafeResponse::SafeHold:SafeResponse::IsolateFault;
 r.summary="Fault detected; recommendation is diagnostic only";return r;
}
LinkReport CommunicationResilienceMonitor::evaluate(const LinkMetrics& m) const {
 LinkReport r;
 if(!finite(m.snr_db)||!finite(m.packet_loss_fraction)||!finite(m.latency_ms)||m.packet_loss_fraction<0||m.packet_loss_fraction>1||m.latency_ms<0){
  r.health=Health::Invalid;r.summary="Invalid link metrics";return r;}
 double snr=std::clamp((m.snr_db+10.0)/40.0,0.0,1.0),loss=1-m.packet_loss_fraction,lat=1/(1+m.latency_ms/100);
 r.quality_score=m.authenticated?(0.35*snr+0.45*loss+0.20*lat):0;
 r.telemetry_degraded=r.quality_score<0.70;
 r.health=r.quality_score<0.35?Health::Critical:(r.telemetry_degraded?Health::Degraded:Health::Nominal);
 r.summary=!m.authenticated?"Reject unauthenticated telemetry":(r.telemetry_degraded?"Telemetry link degraded":"Telemetry link nominal");return r;
}
bool GnssDeniedDeadReckoner::reset(const Vec3& p,const Vec3& v,double u){
 if(!finite(p.x)||!finite(p.y)||!finite(p.z)||!finite(v.x)||!finite(v.y)||!finite(v.z)||!finite(u)||u<0)return false;
 estimate_={p,v,u,true};return true;
}
bool GnssDeniedDeadReckoner::update(const Vec3& f,const Quaternion& q,double dt,double noise){
 if(!estimate_.valid||!finite(f.x)||!finite(f.y)||!finite(f.z)||!finite(dt)||dt<=0||dt>0.1||!finite(noise)||noise<0)return false;
 Vec3 a=rotate(q,f);if(!finite(a.x)||!finite(a.y)||!finite(a.z))return false;
 a.z+=9.80665;Vec3 v0=estimate_.velocity_ned_m_s;
 const Vec3 next_position=add(estimate_.position_ned_m,mul(add(v0,mul(a,0.5*dt)),dt));
 const Vec3 next_velocity=add(v0,mul(a,dt));
 const double next_uncertainty=estimate_.uncertainty_radius_m+(0.02+noise*dt*dt)*dt;
 if(!finite(next_position.x)||!finite(next_position.y)||!finite(next_position.z)||
    !finite(next_velocity.x)||!finite(next_velocity.y)||!finite(next_velocity.z)||!finite(next_uncertainty))return false;
 estimate_.position_ned_m=next_position;estimate_.velocity_ned_m_s=next_velocity;
 estimate_.uncertainty_radius_m=next_uncertainty;return true;
}
PerceptionReport PassiveSensorQualityFusion::evaluate(const SensorObservation* o,std::uint32_t n) const {
 PerceptionReport r;if((n&&!o)||n>1024)return r;double sum=0,w=0;
 for(std::uint32_t i=0;i<n;++i){if(!o[i].timestamp_valid||!finite(o[i].confidence)||!finite(o[i].quality)||o[i].confidence<0||o[i].confidence>1||o[i].quality<0||o[i].quality>1){++r.rejected;continue;}
 sum+=o[i].confidence*o[i].quality;w+=o[i].quality;++r.accepted;}
 if(!r.accepted||w<=1e-12) return r;
 r.fused_confidence=sum/w;
 r.health=r.fused_confidence>=.75?Health::Nominal:(r.fused_confidence>=.4?Health::Degraded:Health::Critical);
 return r;
}
PayloadSafetyReport evaluate_payload_safety(bool disagree,bool latch_valid,bool maintenance){
 PayloadSafetyReport r;
 if(!latch_valid||disagree){r.interlock_active=true;r.requires_human_inspection=true;r.reason="Payload interface interlocked due to sensor disagreement or invalid latch feedback";}
 else if(maintenance){r.interlock_active=true;r.reason="Maintenance override: interlock remains active";}
 else r.reason="Passive status only; no payload actuation interface exists";
 return r;
}
OpticalProtectionReport evaluate_optical_protection(double irradiance,double health){
 OpticalProtectionReport r;
 if(!finite(irradiance)||!finite(health)||irradiance<0||health<0||health>1){r.exposure_anomaly=true;r.sensor_data_suppressed=true;return r;}
 r.exposure_anomaly=irradiance>100000.0;r.sensor_data_suppressed=r.exposure_anomaly||health<0.5;return r;
}
ThermalHealthReport evaluate_thermal_health(double t,double health){
 ThermalHealthReport r;
 if(!finite(t)||!finite(health)||health<0||health>1){r.sensor_invalid=true;return r;}
 r.over_temperature=t>85.0;r.sensor_invalid=health<0.5;return r;
}
}
