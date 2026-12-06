#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/sensor_fusion/sensor_diagnostics.hpp"
#include <cassert>
#include <cmath>
#include <limits>

int main() {
    CoreAI::SensorDiagnostics diagnostics;
    CoreAI::SensorDiagnosticsResult result;
    const CoreAI::SensorObservation observations[] = {
        {10.0, 0.1, 0.9, true},
        {10.5, 0.1, 0.8, true},
        {50.0, 0.1, 1.0, true},
        {0.0, 1.0, 1.0, false}
    };
    const CoreAI::SensorDiagnosticsConfig config;
    assert(diagnostics.evaluate(observations, 4U, config, result));
    assert(result.valid);
    assert(result.disagreement_detected);
    assert(result.accepted_count == 2U);
    assert(result.rejected_count == 2U);
    assert(result.anomalous_count == 1U);
    assert(std::abs(result.estimate - 10.2352941176) < 1e-8);
    assert(result.pairwise_agreement_fraction == 1.0);
    assert(result.confidence > 0.0 && result.confidence < 1.0);

    const CoreAI::SensorObservation invalid[] = {
        {std::numeric_limits<double>::infinity(), 1.0, 1.0, true},
        {1.0, 0.0, 1.0, true}
    };
    assert(diagnostics.evaluate(invalid, 2U, config, result));
    assert(!result.valid);
    assert(result.rejected_count == 2U);

    assert(!diagnostics.evaluate(nullptr, 1U, config, result));
    assert(!result.valid);
    assert(!diagnostics.evaluate(observations,
                                 CoreAI::SensorDiagnostics::maximum_observations + 1U,
                                 config, result));
    return 0;
}
