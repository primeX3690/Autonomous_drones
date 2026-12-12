#include "safety_independent/independent_monitor.hpp"
#include <cmath>

namespace SafetyIndependent {

MonitorResult IndependentSensorMonitor::validate(const SensorSample& sample,
                                                   const SensorLimits& limits,
                                                   std::uint64_t now_ms) {
    SourceState* existing = nullptr;
    SourceState* free_slot = nullptr;
    for (auto& slot : sources_) {
        if (slot.occupied && slot.source_id == sample.source_id) {
            existing = &slot;
            break;
        }
        if (!slot.occupied && free_slot == nullptr) {
            free_slot = &slot;
        }
    }
    const SourceState* previous = existing;
    const bool finite_value = std::isfinite(sample.value);
    const bool valid_limits = std::isfinite(limits.minimum_value) &&
                              std::isfinite(limits.maximum_value) &&
                              limits.minimum_value <= limits.maximum_value;
    const bool in_range = sample.valid && valid_limits && finite_value &&
                          sample.value >= limits.minimum_value &&
                          sample.value <= limits.maximum_value;
    const bool not_stale = sample.timestamp_ms > now_ms ||
                           now_ms - sample.timestamp_ms <= limits.maximum_age_ms;
    const bool not_future = sample.timestamp_ms <= now_ms;
    const bool sequence_unique = previous == nullptr ||
                                 sample.sequence > previous->last_sequence;
    const bool timestamp_advances = previous == nullptr ||
                                    sample.timestamp_ms > previous->last_timestamp_ms;
    const bool authenticated = !limits.authentication_required || sample.authenticated;
    const bool source_matches = sample.source_id != 0 &&
        (limits.expected_source_id == 0 ||
         sample.source_id == limits.expected_source_id) &&
        (existing != nullptr || free_slot != nullptr);

    MonitorResult result;
    result.checks = {
        finite_value ? CheckStatus::Passed : CheckStatus::Failed,
        in_range ? CheckStatus::Passed : CheckStatus::Failed,
        not_stale ? CheckStatus::Passed : CheckStatus::Failed,
        not_future ? CheckStatus::Passed : CheckStatus::Failed,
        sequence_unique ? CheckStatus::Passed : CheckStatus::Failed,
        timestamp_advances ? CheckStatus::Passed : CheckStatus::Failed,
        authenticated ? CheckStatus::Passed : CheckStatus::Failed,
        source_matches ? CheckStatus::Passed : CheckStatus::Failed
    };

    static constexpr const char* failure_reasons[] = {
        "Non-finite sensor value",
        "Invalid sample or configured research range",
        "Sensor sample exceeded maximum age",
        "Future-dated sensor sample",
        "Duplicate or non-increasing sensor sequence number",
        "Sensor timestamp did not advance",
        "Required sample authentication missing",
        "Sensor source identity mismatch"
    };
    for (std::size_t i = 0; i < result.checks.size(); ++i) {
        if (result.checks[i] == CheckStatus::Failed) {
            result.failed_check = static_cast<SensorCheck>(i);
            result.reason = failure_reasons[i];
            result.verdict = Verdict::Reject;
            result.accepted = false;
            result.hold_recommended = true;
            return result;
        }
    }

    SourceState* target = existing != nullptr ? existing : free_slot;
    target->source_id = sample.source_id;
    target->last_sequence = sample.sequence;
    target->last_timestamp_ms = sample.timestamp_ms;
    target->occupied = true;
    result.verdict = Verdict::Accept;
    result.accepted = true;
    result.hold_recommended = false;
    result.reason = "All eight independent sensor checks passed";
    return result;
}

void IndependentSensorMonitor::reset_source(std::uint32_t source_id) {
    for (auto& slot : sources_) {
        if (slot.occupied && slot.source_id == source_id) {
            slot = SourceState{};
            return;
        }
    }
}

} // namespace SafetyIndependent
