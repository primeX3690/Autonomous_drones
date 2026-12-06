#include "core_ai/health_intelligence/health_monitor.hpp"

#include <algorithm>
#include <cmath>

namespace CoreAI {
namespace {

bool finite(double value) {
    return std::isfinite(value);
}

bool valid_limits(const HealthLimits& limits) {
    return finite(limits.propulsion_vibration_warning_g) &&
           limits.propulsion_vibration_warning_g > 0.0 &&
           finite(limits.propulsion_temperature_warning_c) &&
           limits.propulsion_temperature_warning_c > 20.0 &&
           finite(limits.propulsion_efficiency_warning_fraction) &&
           limits.propulsion_efficiency_warning_fraction > 0.0 &&
           limits.propulsion_efficiency_warning_fraction < 1.0 &&
           finite(limits.bus_voltage_min_v) && limits.bus_voltage_min_v > 0.0 &&
           finite(limits.bus_voltage_max_v) && limits.bus_voltage_max_v > limits.bus_voltage_min_v &&
           finite(limits.bus_current_max_a) && limits.bus_current_max_a > 0.0 &&
           finite(limits.battery_temperature_warning_c) &&
           limits.battery_temperature_warning_c > 20.0 &&
           finite(limits.battery_state_of_health_warning_fraction) &&
           limits.battery_state_of_health_warning_fraction > 0.0 &&
           limits.battery_state_of_health_warning_fraction < 1.0 &&
           finite(limits.structural_strain_warning_ratio) &&
           limits.structural_strain_warning_ratio > 0.0 &&
           finite(limits.structural_strain_critical_ratio) &&
           limits.structural_strain_critical_ratio > limits.structural_strain_warning_ratio &&
           finite(limits.component_service_review_fraction) &&
           limits.component_service_review_fraction > 0.0 &&
           limits.component_service_review_fraction <= 1.0;
}

bool valid_sample(const HealthSample& sample) {
    return finite(sample.propulsion_vibration_rms_g) &&
           sample.propulsion_vibration_rms_g >= 0.0 &&
           finite(sample.propulsion_temperature_c) &&
           finite(sample.propulsion_efficiency_fraction) &&
           sample.propulsion_efficiency_fraction >= 0.0 &&
           sample.propulsion_efficiency_fraction <= 1.0 &&
           finite(sample.bus_voltage_v) &&
           finite(sample.bus_current_a) && sample.bus_current_a >= 0.0 &&
           finite(sample.battery_temperature_c) &&
           finite(sample.battery_state_of_health_fraction) &&
           sample.battery_state_of_health_fraction >= 0.0 &&
           sample.battery_state_of_health_fraction <= 1.0 &&
           finite(sample.structural_strain_ratio) && sample.structural_strain_ratio >= 0.0 &&
           finite(sample.component_service_used_fraction) &&
           sample.component_service_used_fraction >= 0.0 &&
           sample.component_service_used_fraction <= 1.0;
}

double margin(double value, double limit) {
    if (limit <= 0.0) return 0.0;
    return std::clamp(1.0 - value / limit, 0.0, 1.0);
}

double lower_is_better_margin(double value, double warning_threshold) {
    return std::clamp((value - warning_threshold) / (1.0 - warning_threshold),
                      0.0, 1.0);
}

} // namespace

bool HealthMonitor::evaluate(const HealthSample& sample, const HealthLimits& limits,
                             HealthAssessment& assessment) const {
    assessment = HealthAssessment{};
    if (!valid_limits(limits) || !valid_sample(sample)) {
        return false;
    }

    HealthAssessment result;
    result.state = HealthState::Nominal;
    result.maintenance_review_required = false;
    result.propulsion_health_fraction = std::min({
        margin(sample.propulsion_vibration_rms_g, limits.propulsion_vibration_warning_g),
        margin(std::max(0.0, sample.propulsion_temperature_c - 20.0),
               std::max(1.0, limits.propulsion_temperature_warning_c - 20.0)),
        lower_is_better_margin(sample.propulsion_efficiency_fraction,
                               limits.propulsion_efficiency_warning_fraction)
    });
    result.power_health_fraction = std::min({
        lower_is_better_margin(sample.battery_state_of_health_fraction,
                               limits.battery_state_of_health_warning_fraction),
        margin(std::abs(sample.bus_voltage_v -
                        (limits.bus_voltage_min_v + limits.bus_voltage_max_v) / 2.0),
               (limits.bus_voltage_max_v - limits.bus_voltage_min_v) / 2.0),
        margin(sample.bus_current_a, limits.bus_current_max_a),
        margin(std::max(0.0, sample.battery_temperature_c - 20.0),
               std::max(1.0, limits.battery_temperature_warning_c - 20.0))
    });
    result.structural_margin_fraction =
        std::clamp(1.0 - sample.structural_strain_ratio /
                   limits.structural_strain_critical_ratio, 0.0, 1.0);
    result.service_margin_fraction =
        std::clamp(1.0 - sample.component_service_used_fraction, 0.0, 1.0);

    if (sample.propulsion_vibration_rms_g >= limits.propulsion_vibration_warning_g) {
        result.flags |= PropulsionVibrationHigh;
    }
    if (sample.propulsion_temperature_c >= limits.propulsion_temperature_warning_c) {
        result.flags |= PropulsionTemperatureHigh;
    }
    if (sample.propulsion_efficiency_fraction <= limits.propulsion_efficiency_warning_fraction) {
        result.flags |= PropulsionEfficiencyLow;
    }
    if (sample.bus_voltage_v < limits.bus_voltage_min_v ||
        sample.bus_voltage_v > limits.bus_voltage_max_v) {
        result.flags |= PowerBusVoltageOutOfRange;
    }
    if (sample.bus_current_a >= limits.bus_current_max_a) {
        result.flags |= PowerBusCurrentHigh;
    }
    if (sample.battery_temperature_c >= limits.battery_temperature_warning_c) {
        result.flags |= BatteryTemperatureHigh;
    }
    if (sample.battery_state_of_health_fraction <=
        limits.battery_state_of_health_warning_fraction) {
        result.flags |= BatteryStateOfHealthLow;
    }
    if (sample.structural_strain_ratio >= limits.structural_strain_warning_ratio) {
        result.flags |= StructuralStrainHigh;
    }
    if (sample.structural_strain_ratio >= limits.structural_strain_critical_ratio) {
        result.flags |= StructuralStrainCritical;
    }
    if (sample.component_service_used_fraction >= limits.component_service_review_fraction) {
        result.flags |= ComponentServiceReviewDue;
    }

    if ((result.flags & StructuralStrainCritical) != 0U) {
        result.state = HealthState::MaintenanceReview;
        result.maintenance_review_required = true;
    } else if (result.flags != HealthNone) {
        result.state = HealthState::Degraded;
        result.maintenance_review_required =
            (result.flags & ComponentServiceReviewDue) != 0U;
    }

    assessment = result;
    return true;
}

} // namespace CoreAI
