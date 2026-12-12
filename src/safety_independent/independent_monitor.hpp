#ifndef SAFETY_INDEPENDENT_MONITOR_HPP
#define SAFETY_INDEPENDENT_MONITOR_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace SafetyIndependent {

enum class Verdict : std::uint8_t { Accept, Reject, Degraded, HoldRecommended };
enum class SensorCheck : std::uint8_t {
    FiniteValue,
    RangeValidation,
    StaleData,
    FutureTimestamp,
    DuplicateSequence,
    TimestampRollback,
    Authentication,
    SourceIdentity,
    Count
};
enum class CheckStatus : std::uint8_t { Passed, Failed };
inline constexpr std::size_t sensor_check_count =
    static_cast<std::size_t>(SensorCheck::Count);

constexpr std::size_t check_index(SensorCheck check) {
    return static_cast<std::size_t>(check);
}

struct SensorSample {
    std::uint32_t source_id{0};
    std::uint64_t sequence{0};
    std::uint64_t timestamp_ms{0};
    double value{0.0};
    bool valid{true};
    bool authenticated{true};
};

struct SensorLimits {
    double minimum_value{-1.0e9};
    double maximum_value{1.0e9};
    std::uint64_t maximum_age_ms{250};
    bool authentication_required{false};
    std::uint32_t expected_source_id{0};
};

struct MonitorResult {
    Verdict verdict{Verdict::Reject};
    bool accepted{false};
    bool hold_recommended{true};
    const char* reason{"Uninitialized monitor result"};
    std::array<CheckStatus, sensor_check_count> checks{};
    SensorCheck failed_check{SensorCheck::Count};

    bool passed(SensorCheck check) const {
        const auto index = check_index(check);
        return index < checks.size() && checks[index] == CheckStatus::Passed;
    }
};

// Independent, software-only cross-check. It deliberately does not call the
// edge-case evaluator or SafetySupervisor and has no flight-control outputs.
class IndependentSensorMonitor {
public:
    static constexpr std::size_t max_tracked_sources = 64U;

    MonitorResult validate(const SensorSample& sample,
                           const SensorLimits& limits,
                           std::uint64_t now_ms);
    void reset_source(std::uint32_t source_id);
private:
    struct SourceState {
        std::uint32_t source_id{0};
        std::uint64_t last_sequence{0};
        std::uint64_t last_timestamp_ms{0};
        bool occupied{false};
    };
    std::array<SourceState, max_tracked_sources> sources_{};
};

} // namespace SafetyIndependent
#endif
