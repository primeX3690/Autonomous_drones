#include "platform/realtime_timer.hpp"

#include <algorithm>
#include <cstdlib>
#include <new>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <cerrno>
#include <ctime>
#endif

namespace {

thread_local std::uint64_t g_tls_alloc_count = 0ULL;
thread_local std::uint64_t g_tls_alloc_bytes = 0ULL;
thread_local std::uint32_t g_tls_guard_depth = 0U;

void* tracked_alloc(std::size_t size) {
    if (size == 0U) size = 1U;
    void* ptr = std::malloc(size);
    if (ptr != nullptr && g_tls_guard_depth > 0U) {
        ++g_tls_alloc_count;
        g_tls_alloc_bytes += static_cast<std::uint64_t>(size);
    }
    return ptr;
}

void tracked_free(void* ptr) noexcept {
    std::free(ptr);
}

} // namespace

void* operator new(std::size_t size) {
    void* ptr = tracked_alloc(size);
    if (ptr == nullptr) throw std::bad_alloc();
    return ptr;
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    return tracked_alloc(size);
}

void* operator new[](std::size_t size) {
    void* ptr = tracked_alloc(size);
    if (ptr == nullptr) throw std::bad_alloc();
    return ptr;
}

void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    return tracked_alloc(size);
}

void operator delete(void* ptr) noexcept {
    tracked_free(ptr);
}

void operator delete(void* ptr, std::size_t) noexcept {
    tracked_free(ptr);
}

void operator delete(void* ptr, const std::nothrow_t&) noexcept {
    tracked_free(ptr);
}

void operator delete[](void* ptr) noexcept {
    tracked_free(ptr);
}

void operator delete[](void* ptr, std::size_t) noexcept {
    tracked_free(ptr);
}

void operator delete[](void* ptr, const std::nothrow_t&) noexcept {
    tracked_free(ptr);
}

namespace Platform {

RealtimeAllocationGuard::RealtimeAllocationGuard()
    : start_allocations_(g_tls_alloc_count),
      start_bytes_(g_tls_alloc_bytes),
      active_(true) {
    ++g_tls_guard_depth;
}

RealtimeAllocationGuard::~RealtimeAllocationGuard() {
    if (active_ && g_tls_guard_depth > 0U) {
        --g_tls_guard_depth;
    }
}

std::uint64_t RealtimeAllocationGuard::allocations() const {
    return g_tls_alloc_count - start_allocations_;
}

std::uint64_t RealtimeAllocationGuard::bytes_allocated() const {
    return g_tls_alloc_bytes - start_bytes_;
}

std::uint64_t RealtimeAllocationGuard::thread_allocation_count() {
    return g_tls_alloc_count;
}

std::uint64_t RealtimeAllocationGuard::thread_allocated_bytes() {
    return g_tls_alloc_bytes;
}

std::uint64_t MonotonicLoopTimer::monotonic_now_ns() {
#ifdef _WIN32
    static const std::uint64_t frequency = []() -> std::uint64_t {
        LARGE_INTEGER freq{};
        QueryPerformanceFrequency(&freq);
        return freq.QuadPart > 0 ? static_cast<std::uint64_t>(freq.QuadPart) : 1ULL;
    }();
    LARGE_INTEGER counter{};
    QueryPerformanceCounter(&counter);
    const std::uint64_t ticks = static_cast<std::uint64_t>(counter.QuadPart);
    const std::uint64_t whole_seconds = ticks / frequency;
    const std::uint64_t rem_ticks = ticks % frequency;
    return whole_seconds * 1000000000ULL + (rem_ticks * 1000000000ULL) / frequency;
#else
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<std::uint64_t>(ts.tv_nsec);
#endif
}

void MonotonicLoopTimer::sleep_until_ns(std::uint64_t target_ns) {
#ifdef _WIN32
    std::uint64_t now = monotonic_now_ns();
    if (now >= target_ns) return;

    // Coarse OS wait for large intervals (> 2 ms), then deterministic QPC spin for sub-ms precision.
    const std::uint64_t remaining = target_ns - now;
    if (remaining > 2000000ULL) {
        const DWORD coarse_ms = static_cast<DWORD>((remaining - 1500000ULL) / 1000000ULL);
        if (coarse_ms > 0U) {
            Sleep(coarse_ms);
        }
    }
    while (monotonic_now_ns() < target_ns) {
        YieldProcessor();
    }
#elif defined(__linux__)
    struct timespec req {};
    req.tv_sec = static_cast<time_t>(target_ns / 1000000000ULL);
    req.tv_nsec = static_cast<long>(target_ns % 1000000000ULL);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &req, nullptr) == EINTR) {
    }
#else
    const std::uint64_t now = monotonic_now_ns();
    if (now >= target_ns) return;
    const std::uint64_t remaining = target_ns - now;
    struct timespec req {};
    req.tv_sec = static_cast<time_t>(remaining / 1000000000ULL);
    req.tv_nsec = static_cast<long>(remaining % 1000000000ULL);
    while (nanosleep(&req, &req) == -1 && errno == EINTR) {
    }
#endif
}

bool MonotonicLoopTimer::configure(std::uint64_t period_ns) {
    if (period_ns == 0ULL) return false;
    period_ns_ = period_ns;
    reset_telemetry();
    started_ = false;
    return true;
}

void MonotonicLoopTimer::start() {
    next_deadline_ns_ = monotonic_now_ns() + period_ns_;
    cycle_start_ns_ = next_deadline_ns_ - period_ns_;
    started_ = true;
}

void MonotonicLoopTimer::begin_cycle() {
    const std::uint64_t now = monotonic_now_ns();
    if (!started_) {
        next_deadline_ns_ = now + period_ns_;
        started_ = true;
        telemetry_.last_jitter_ns = 0ULL;
    } else {
        const std::uint64_t ideal_start = next_deadline_ns_ - period_ns_;
        telemetry_.last_jitter_ns = now >= ideal_start ? (now - ideal_start) : (ideal_start - now);
        if (telemetry_.last_jitter_ns > telemetry_.max_jitter_ns) {
            telemetry_.max_jitter_ns = telemetry_.last_jitter_ns;
        }
    }
    cycle_start_ns_ = now;
}

bool MonotonicLoopTimer::end_cycle(bool sleep_until_next) {
    const std::uint64_t end_ns = monotonic_now_ns();
    const std::uint64_t exec_ns = end_ns >= cycle_start_ns_ ? (end_ns - cycle_start_ns_) : 0ULL;

    ++telemetry_.total_cycles;
    total_exec_ns_ += exec_ns;
    telemetry_.last_exec_ns = exec_ns;
    if (telemetry_.total_cycles == 1ULL || exec_ns < telemetry_.min_exec_ns) {
        telemetry_.min_exec_ns = exec_ns;
    }
    if (exec_ns > telemetry_.max_exec_ns) {
        telemetry_.max_exec_ns = exec_ns;
    }
    telemetry_.avg_exec_ns = total_exec_ns_ / telemetry_.total_cycles;

    const bool overran = exec_ns > period_ns_;
    telemetry_.last_cycle_overran = overran;
    if (overran) {
        ++telemetry_.overrun_cycles;
        ++telemetry_.consecutive_overruns;
        if (telemetry_.consecutive_overruns > telemetry_.max_consecutive_overruns) {
            telemetry_.max_consecutive_overruns = telemetry_.consecutive_overruns;
        }
    } else {
        telemetry_.consecutive_overruns = 0ULL;
    }

    if (end_ns > next_deadline_ns_) {
        const std::uint64_t missed = 1ULL + (end_ns - next_deadline_ns_) / period_ns_;
        telemetry_.missed_deadlines += missed;
        next_deadline_ns_ = end_ns + period_ns_;
    } else {
        if (sleep_until_next) {
            sleep_until_ns(next_deadline_ns_);
        }
        next_deadline_ns_ += period_ns_;
    }
    return !overran;
}

void MonotonicLoopTimer::reset_telemetry() {
    telemetry_ = LoopTimingTelemetry{};
    telemetry_.target_period_ns = period_ns_;
    total_exec_ns_ = 0ULL;
}

} // namespace Platform
