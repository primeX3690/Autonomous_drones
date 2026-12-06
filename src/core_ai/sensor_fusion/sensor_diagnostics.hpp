#ifndef CORE_AI_SENSOR_FUSION_SENSOR_DIAGNOSTICS_HPP
#define CORE_AI_SENSOR_FUSION_SENSOR_DIAGNOSTICS_HPP

#include <cstddef>

namespace CoreAI {

struct SensorObservation {
    double value{0.0};
    double variance{1.0};
    double confidence{1.0};
    bool valid{true};
};

struct SensorDiagnosticsConfig {
    double absolute_disagreement_limit{5.0};
    double outlier_sigma_limit{3.0};
    std::size_t minimum_agreeing_sensors{2U};
};

struct SensorDiagnosticsResult {
    double estimate{0.0};
    double confidence{0.0};
    double pairwise_agreement_fraction{0.0};
    std::size_t accepted_count{0U};
    std::size_t rejected_count{0U};
    std::size_t anomalous_count{0U};
    bool valid{false};
    bool disagreement_detected{false};
};

class SensorDiagnostics {
public:
    static constexpr std::size_t maximum_observations = 32U;

    bool evaluate(const SensorObservation* observations, std::size_t count,
                  const SensorDiagnosticsConfig& config,
                  SensorDiagnosticsResult& result) const;
};

} // namespace CoreAI

#endif
