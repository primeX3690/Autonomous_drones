#ifdef NDEBUG
#undef NDEBUG
#endif
#include "safety_independent/independent_monitor.hpp"
#include <cassert>
#include <limits>

using namespace SafetyIndependent;

int main() {
    IndependentSensorMonitor monitor;
    const SensorLimits limits{-100.0, 100.0, 100, true};
    SensorSample good{1, 1, 1000, 12.5, true, true};
    auto r = monitor.validate(good, limits, 1050);
    assert(r.accepted && r.verdict == Verdict::Accept && !r.hold_recommended);
    assert(r.failed_check == SensorCheck::Count);
    for (const auto status : r.checks) assert(status == CheckStatus::Passed);
    assert(r.checks.size() == sensor_check_count);

    // Fault injection: NaN, infinity, stale/future samples, range, auth,
    // duplicate sequence and timestamp rollback must all be rejected.
    auto bad = good; bad.sequence = 2; bad.timestamp_ms = 1051; bad.value = std::numeric_limits<double>::quiet_NaN();
    auto rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::FiniteValue);
    bad.value = std::numeric_limits<double>::infinity();
    rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::FiniteValue);
    bad.value = 101.0;
    rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::RangeValidation);
    bad.value = 1.0; bad.authenticated = false;
    rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::Authentication);
    bad.authenticated = true; bad.timestamp_ms = 900;
    rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::StaleData);
    bad.timestamp_ms = 1200;
    rejected = monitor.validate(bad, limits, 1100);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::FutureTimestamp);
    bad.timestamp_ms = 1000; bad.sequence = 1;
    rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::DuplicateSequence);
    bad.sequence = 2; bad.timestamp_ms = 999;
    rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::TimestampRollback);
    bad.sequence = 0; bad.timestamp_ms = 1051;
    rejected = monitor.validate(bad, limits, 1051);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::DuplicateSequence);

    monitor.reset_source(1);
    SensorSample after_reset{1, 1, 1100, 0.0, true, true};
    assert(monitor.validate(after_reset, limits, 1100).accepted);
    SensorSample zero_source{0, 1, 1100, 0.0, true, true};
    rejected = monitor.validate(zero_source, limits, 1100);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::SourceIdentity);
    const SensorLimits wrong_source{-100.0, 100.0, 100, true, 2};
    rejected = monitor.validate(SensorSample{3, 1, 1050, 12.5, true, true},
                                wrong_source, 1050);
    assert(!rejected.accepted && rejected.failed_check == SensorCheck::SourceIdentity);

    // Configuration-integrity group: reject non-finite and reversed limits.
    const SensorLimits nan_limits{std::numeric_limits<double>::quiet_NaN(), 100.0, 100, true};
    assert(!monitor.validate(SensorSample{2, 1, 1100, 1.0, true, true}, nan_limits, 1100).accepted);
    const SensorLimits reversed_limits{100.0, -100.0, 100, true};
    assert(!monitor.validate(SensorSample{3, 1, 1100, 1.0, true, true}, reversed_limits, 1100).accepted);

    // Invalid samples must not poison sequence/timestamp history.
    monitor.reset_source(4);
    SensorSample recovered{4, 1, 1100, 1.0, true, true};
    auto recovered_result = monitor.validate(recovered, limits, 1100);
    assert(recovered_result.accepted);
    SensorSample rejected_next{4, 2, 1200, std::numeric_limits<double>::infinity(), true, true};
    assert(!monitor.validate(rejected_next, limits, 1200).accepted);
    SensorSample valid_next{4, 2, 1201, 2.0, true, true};
    assert(monitor.validate(valid_next, limits, 1201).accepted);
    return 0;
}
