#ifndef CORE_AI_HEALTH_INTELLIGENCE_HEALTH_MONITOR_HPP
#define CORE_AI_HEALTH_INTELLIGENCE_HEALTH_MONITOR_HPP

#include <cstdint>

namespace CoreAI {

struct HealthSample {
    double propulsion_vibration_rms_g{0.0};
    double propulsion_temperature_c{20.0};
    double propulsion_efficiency_fraction{1.0};
    double bus_voltage_v{24.0};
    double bus_current_a{0.0};
    double battery_temperature_c{20.0};
    double battery_state_of_health_fraction{1.0};
    double structural_strain_ratio{0.0};
    double component_service_used_fraction{0.0};
};

struct HealthLimits {
    double propulsion_vibration_warning_g{0.5};
    double propulsion_temperature_warning_c{90.0};
    double propulsion_efficiency_warning_fraction{0.75};
    double bus_voltage_min_v{18.0};
    double bus_voltage_max_v{30.0};
    double bus_current_max_a{100.0};
    double battery_temperature_warning_c{55.0};
    double battery_state_of_health_warning_fraction{0.70};
    double structural_strain_warning_ratio{0.80};
    double structural_strain_critical_ratio{1.0};
    double component_service_review_fraction{0.90};
};

enum class HealthState : std::uint8_t {
    Nominal,
    Degraded,
    MaintenanceReview,
    InvalidInput
};

enum HealthFlag : std::uint32_t {
    HealthNone = 0U,
    PropulsionVibrationHigh = 1U << 0U,
    PropulsionTemperatureHigh = 1U << 1U,
    PropulsionEfficiencyLow = 1U << 2U,
    PowerBusVoltageOutOfRange = 1U << 3U,
    PowerBusCurrentHigh = 1U << 4U,
    BatteryTemperatureHigh = 1U << 5U,
    BatteryStateOfHealthLow = 1U << 6U,
    StructuralStrainHigh = 1U << 7U,
    StructuralStrainCritical = 1U << 8U,
    ComponentServiceReviewDue = 1U << 9U
};

struct HealthAssessment {
    HealthState state{HealthState::InvalidInput};
    std::uint32_t flags{HealthNone};
    double propulsion_health_fraction{0.0};
    double power_health_fraction{0.0};
    double structural_margin_fraction{0.0};
    double service_margin_fraction{0.0};
    bool maintenance_review_required{true};
};

class HealthMonitor {
public:
    bool evaluate(const HealthSample& sample, const HealthLimits& limits,
                  HealthAssessment& assessment) const;
};

} // namespace CoreAI

#endif
