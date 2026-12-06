#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/health_intelligence/health_monitor.hpp"
#include <cassert>
#include <limits>

int main() {
    CoreAI::HealthMonitor monitor;
    CoreAI::HealthAssessment assessment;
    const CoreAI::HealthSample nominal;
    const CoreAI::HealthLimits limits;
    assert(monitor.evaluate(nominal, limits, assessment));
    assert(assessment.state == CoreAI::HealthState::Nominal);
    assert(assessment.flags == CoreAI::HealthNone);
    assert(!assessment.maintenance_review_required);
    const double nominal_propulsion_health = assessment.propulsion_health_fraction;
    const double nominal_power_health = assessment.power_health_fraction;

    CoreAI::HealthSample degraded = nominal;
    degraded.propulsion_vibration_rms_g = limits.propulsion_vibration_warning_g;
    degraded.battery_state_of_health_fraction =
        limits.battery_state_of_health_warning_fraction;
    assert(monitor.evaluate(degraded, limits, assessment));
    assert(assessment.state == CoreAI::HealthState::Degraded);
    assert(assessment.propulsion_health_fraction < nominal_propulsion_health);
    assert(assessment.power_health_fraction < nominal_power_health);
    assert((assessment.flags & CoreAI::PropulsionVibrationHigh) != 0U);
    assert((assessment.flags & CoreAI::BatteryStateOfHealthLow) != 0U);

    CoreAI::HealthSample critical = nominal;
    critical.structural_strain_ratio = limits.structural_strain_critical_ratio;
    critical.component_service_used_fraction = limits.component_service_review_fraction;
    assert(monitor.evaluate(critical, limits, assessment));
    assert(assessment.state == CoreAI::HealthState::MaintenanceReview);
    assert(assessment.maintenance_review_required);
    assert((assessment.flags & CoreAI::StructuralStrainCritical) != 0U);
    assert((assessment.flags & CoreAI::ComponentServiceReviewDue) != 0U);

    CoreAI::HealthSample invalid = nominal;
    invalid.bus_voltage_v = std::numeric_limits<double>::quiet_NaN();
    assert(!monitor.evaluate(invalid, limits, assessment));
    assert(assessment.state == CoreAI::HealthState::InvalidInput);

    CoreAI::HealthLimits invalid_limits = limits;
    invalid_limits.structural_strain_critical_ratio =
        invalid_limits.structural_strain_warning_ratio;
    assert(!monitor.evaluate(nominal, invalid_limits, assessment));
    return 0;
}
