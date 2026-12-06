#include "core_ai/sensor_fusion/sensor_diagnostics.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace CoreAI {
namespace {

bool finite(double value) {
    return std::isfinite(value);
}

bool valid_config(const SensorDiagnosticsConfig& config) {
    return finite(config.absolute_disagreement_limit) &&
           config.absolute_disagreement_limit >= 0.0 &&
           finite(config.outlier_sigma_limit) && config.outlier_sigma_limit > 0.0 &&
           config.minimum_agreeing_sensors > 0U &&
           config.minimum_agreeing_sensors <= SensorDiagnostics::maximum_observations;
}

double median(std::array<double, SensorDiagnostics::maximum_observations>& values,
              std::size_t count) {
    std::sort(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(count));
    const std::size_t middle = count / 2U;
    if ((count % 2U) != 0U) return values[middle];
    return (values[middle - 1U] + values[middle]) * 0.5;
}

} // namespace

bool SensorDiagnostics::evaluate(const SensorObservation* observations, std::size_t count,
                                 const SensorDiagnosticsConfig& config,
                                 SensorDiagnosticsResult& result) const {
    result = SensorDiagnosticsResult{};
    if (observations == nullptr || count == 0U || count > maximum_observations ||
        !valid_config(config)) {
        return false;
    }

    std::array<double, maximum_observations> values{};
    std::array<double, maximum_observations> variances{};
    std::array<double, maximum_observations> confidences{};
    std::size_t usable_count = 0U;
    for (std::size_t index = 0U; index < count; ++index) {
        const auto& observation = observations[index];
        if (!observation.valid) {
            ++result.rejected_count;
            continue;
        }
        if (!finite(observation.value) || !finite(observation.variance) ||
            observation.variance <= 0.0 || !finite(observation.confidence) ||
            observation.confidence <= 0.0 || observation.confidence > 1.0) {
            ++result.rejected_count;
            continue;
        }
        values[usable_count] = observation.value;
        variances[usable_count] = observation.variance;
        confidences[usable_count] = observation.confidence;
        ++usable_count;
    }

    if (usable_count == 0U) return true;

    auto sorted_values = values;
    const double center = median(sorted_values, usable_count);
    std::array<bool, maximum_observations> inlier{};
    double weighted_sum = 0.0;
    double total_weight = 0.0;
    double confidence_sum = 0.0;
    for (std::size_t index = 0U; index < usable_count; ++index) {
        const double residual = std::abs(values[index] - center);
        const double threshold = std::max(config.absolute_disagreement_limit,
                                          config.outlier_sigma_limit *
                                          std::sqrt(variances[index]));
        if (residual > threshold) {
            ++result.anomalous_count;
            ++result.rejected_count;
            continue;
        }
        inlier[index] = true;
        const double weight = confidences[index] / variances[index];
        weighted_sum += values[index] * weight;
        total_weight += weight;
        confidence_sum += confidences[index];
        ++result.accepted_count;
    }

    result.disagreement_detected = result.anomalous_count != 0U;
    if (result.accepted_count != 0U && total_weight > 0.0) {
        result.estimate = weighted_sum / total_weight;
        result.confidence = (confidence_sum / static_cast<double>(result.accepted_count)) *
                            (static_cast<double>(result.accepted_count) /
                             static_cast<double>(count));
        result.valid = finite(result.estimate) && finite(result.confidence);
    }

    std::size_t pair_count = 0U;
    std::size_t agreeing_pair_count = 0U;
    for (std::size_t first = 0U; first < usable_count; ++first) {
        if (!inlier[first]) continue;
        for (std::size_t second = first + 1U; second < usable_count; ++second) {
            if (!inlier[second]) continue;
            ++pair_count;
            if (std::abs(values[first] - values[second]) <=
                config.absolute_disagreement_limit) {
                ++agreeing_pair_count;
            }
        }
    }
    result.pairwise_agreement_fraction = pair_count == 0U ? 1.0 :
        static_cast<double>(agreeing_pair_count) / static_cast<double>(pair_count);
    if (result.accepted_count < config.minimum_agreeing_sensors) {
        result.disagreement_detected = true;
    }
    return true;
}

} // namespace CoreAI
