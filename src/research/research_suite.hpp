#ifndef RESEARCH_SUITE_HPP
#define RESEARCH_SUITE_HPP
#include <cstdint>
#include <string>
namespace Research {
enum class Health { Nominal, Degraded, Critical, Invalid };
enum class SafeResponse { Monitor, RejectInput, IsolateFault, SafeHold, HumanReview };
struct FaultInputs { bool imu_fresh{true}, barometer_fresh{true}, actuator_feedback_consistent{true}, power_bus_healthy{true}; double sensor_age_s{0}; };
struct FaultReport { Health health{Health::Nominal}; SafeResponse response{SafeResponse::Monitor}; std::uint32_t fault_mask{0}; std::string summary; };
class AvionicsFaultMonitor { public: FaultReport evaluate(const FaultInputs&) const; };
struct LinkMetrics { double snr_db{30},packet_loss_fraction{0},latency_ms{10}; bool authenticated{true}; };
struct LinkReport { Health health{Health::Nominal}; double quality_score{1}; bool telemetry_degraded{false}; std::string summary; };
class CommunicationResilienceMonitor { public: LinkReport evaluate(const LinkMetrics&) const; };
struct Vec3 { double x{0},y{0},z{0}; };
struct Quaternion { double w{1},x{0},y{0},z{0}; };
struct NavigationEstimate { Vec3 position_ned_m{},velocity_ned_m_s{}; double uncertainty_radius_m{0}; bool valid{false}; };
class GnssDeniedDeadReckoner {
public: bool reset(const Vec3&,const Vec3&,double); bool update(const Vec3&,const Quaternion&,double,double); const NavigationEstimate& estimate() const{return estimate_;}
private: NavigationEstimate estimate_{};
};
struct SensorObservation { double confidence{0},quality{0}; bool timestamp_valid{true}; };
struct PerceptionReport { Health health{Health::Invalid}; double fused_confidence{0}; std::uint32_t accepted{0},rejected{0}; };
class PassiveSensorQualityFusion { public: PerceptionReport evaluate(const SensorObservation*,std::uint32_t) const; };
struct PayloadSafetyReport { bool interlock_active{false}; bool requires_human_inspection{false}; std::string reason; };
PayloadSafetyReport evaluate_payload_safety(bool sensor_disagreement,bool latch_feedback_valid,bool maintenance_override);
struct OpticalProtectionReport { bool exposure_anomaly{false}; bool sensor_data_suppressed{false}; };
OpticalProtectionReport evaluate_optical_protection(double irradiance_w_m2,double sensor_health);
struct ThermalHealthReport { bool over_temperature{false}; bool sensor_invalid{false}; };
ThermalHealthReport evaluate_thermal_health(double temperature_c,double sensor_health);
}
#endif
