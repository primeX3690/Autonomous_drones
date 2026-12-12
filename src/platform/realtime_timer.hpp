#ifndef PLATFORM_REALTIME_TIMER_HPP
#define PLATFORM_REALTIME_TIMER_HPP

#include <cstdint>

namespace Platform {

// Scoped guard that verifies zero dynamic heap allocations occur on the current thread
// during deterministic 5 kHz control-loop execution.
class RealtimeAllocationGuard {
public:
    RealtimeAllocationGuard();
    ~RealtimeAllocationGuard();

    RealtimeAllocationGuard(const RealtimeAllocationGuard&) = delete;
    RealtimeAllocationGuard& operator=(const RealtimeAllocationGuard&) = delete;

    std::uint64_t allocations() const;
    std::uint64_t bytes_allocated() const;
    bool violated() const { return allocations() > 0U; }

    static std::uint64_t thread_allocation_count();
    static std::uint64_t thread_allocated_bytes();

private:
    std::uint64_t start_allocations_{0U};
    std::uint64_t start_bytes_{0U};
    bool active_{true};
};

struct LoopTimingTelemetry {
    std::uint64_t target_period_ns{200000ULL};
    std::uint64_t total_cycles{0ULL};
    std::uint64_t overrun_cycles{0ULL};
    std::uint64_t missed_deadlines{0ULL};
    std::uint64_t consecutive_overruns{0ULL};
    std::uint64_t max_consecutive_overruns{0ULL};
    std::uint64_t last_exec_ns{0ULL};
    std::uint64_t min_exec_ns{0ULL};
    std::uint64_t max_exec_ns{0ULL};
    std::uint64_t avg_exec_ns{0ULL};
    std::uint64_t last_jitter_ns{0ULL};
    std::uint64_t max_jitter_ns{0ULL};
    bool last_cycle_overran{false};
};

// Cross-platform high-resolution monotonic loop timer with cycle-overrun telemetry.
// Uses QueryPerformanceCounter + high-res waitable timer on Windows and
// clock_gettime / clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME) on POSIX/Linux.
class MonotonicLoopTimer {
public:
    static std::uint64_t monotonic_now_ns();
    static void sleep_until_ns(std::uint64_t target_ns);

    bool configure(std::uint64_t period_ns = 200000ULL);
    void start();
    void begin_cycle();
    // Returns true if cycle execution finished within target_period_ns, false on overrun.
    bool end_cycle(bool sleep_until_next = true);
    void reset_telemetry();

    const LoopTimingTelemetry& telemetry() const { return telemetry_; }
    std::uint64_t period_ns() const { return period_ns_; }

private:
    std::uint64_t period_ns_{200000ULL};
    std::uint64_t next_deadline_ns_{0ULL};
    std::uint64_t cycle_start_ns_{0ULL};
    std::uint64_t total_exec_ns_{0ULL};
    LoopTimingTelemetry telemetry_{};
    bool started_{false};
};

} // namespace Platform

#endif
