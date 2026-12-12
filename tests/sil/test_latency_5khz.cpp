#ifdef NDEBUG
#undef NDEBUG
#endif
#include "config.hpp"
#include "core_ai/decision_engine/engine.hpp"
#include "core_ai/flight_dynamics/control_allocation.hpp"
#include "core_ai/sensor_fusion/navigation_ekf.hpp"
#include "edge_handlers/edge_case_adapters.hpp"
#include "failure_modes/safety_registry.hpp"
#include "platform/realtime_timer.hpp"
#include "safety/arming_guard.hpp"
#include "safety/failsafe_manager.hpp"
#include "safety_independent/independent_monitor.hpp"
#include "telemetry/blackbox_logger.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <numeric>

int main() {
    constexpr std::size_t iterations = 2000;
    constexpr std::uint64_t budget_ns = AvionicsConfig::FAST_LOOP_PERIOD_NS;
    CoreAI::DecisionEngine decision_engine;
    decision_engine.init();

    CoreAI::ControlMixer mixer;
    assert(mixer.configure_quad_x(0.25, 20.0, 1.5));
    CoreAI::MixerAllocationResult mix_result{};

    CoreAI::NavigationEkf ekf;
    assert(ekf.initialize({{0.0, 0.0, -10.0}, {1.0, 0.0, 0.0}},
                          {1.0, 1.0, 1.0}, {0.5, 0.5, 0.5}));

    Safety::ArmingGuard arming_guard;
    Safety::ArmingConfig arm_cfg{};
    arm_cfg.gyro_convergence_samples_required = 2U;
    assert(arming_guard.configure(arm_cfg));
    Safety::FailsafeManager failsafe_mgr;
    assert(failsafe_mgr.configure(Safety::FailsafeConfig{}));
    Telemetry::BlackboxLogger blackbox;
    assert(blackbox.start("latency_5khz_blackbox.bin", AvionicsConfig::FAST_LOOP_FREQ_HZ));

    std::array<EdgeHandlers::EdgeCaseActivation,
               EdgeHandlers::registered_edge_case_count> edge_inputs{};
    for (std::size_t i = 0; i < edge_inputs.size(); ++i) {
        edge_inputs[i] = {
            static_cast<std::uint32_t>(i + 1),
            Research::EdgeCaseInput{0.0, 0.0, true, true}
        };
    }

    EdgeHandlers::EdgeCaseRuntime edge_runtime;
    FailureModes::SafetySupervisor safety_supervisor;
    FailureModes::SafetyInputs safety_inputs;
    SafetyIndependent::IndependentSensorMonitor sensor_monitor;
    const SafetyIndependent::SensorLimits sensor_limits{-100.0, 100.0, 1, true, 1};
    std::array<std::uint64_t, iterations> cycle_times_ns{};

    Platform::MonotonicLoopTimer timer;
    assert(timer.configure(budget_ns));
    timer.start();

    std::uint64_t loop_allocations = 0ULL;
    {
        Platform::RealtimeAllocationGuard alloc_guard;
        for (std::size_t i = 0; i < iterations; ++i) {
            timer.begin_cycle();
            decision_engine.evaluate_tactical_state();
            const auto edge_decision = edge_runtime.evaluate(edge_inputs);
            const auto safety_decision = safety_supervisor.evaluate(safety_inputs);
            const auto timestamp = static_cast<std::uint64_t>(i + 1);
            const auto sensor_result = sensor_monitor.validate(
                {1, static_cast<std::uint64_t>(i + 1), timestamp, 12.5, true, true},
                sensor_limits, timestamp);
            assert(ekf.predict_imu({0.0, 0.0, -9.80665}, {0.0, 0.0, 0.0},
                                   AvionicsConfig::FAST_LOOP_PERIOD_S, 0.05));
            assert(mixer.allocate({0.1, -0.1, 0.05, 25.0}, mix_result));
            const auto arm_status = arming_guard.update_from_ekf(
                ekf, {0.0, 0.0, 0.0}, true, 24.2, timestamp + 100ULL,
                timestamp + 100ULL, timestamp + 100ULL, false, true);
            const auto fs_decision = failsafe_mgr.evaluate({
                ekf.estimate().position_ned_m,
                ekf.estimate().attitude_body_to_ned,
                24.2, 0U, arm_status.armed
            });
            assert(blackbox.push_frame(Telemetry::make_blackbox_frame(
                timestamp * 200ULL, {0.0, 0.0, -9.80665}, {0.0, 0.0, 0.0},
                ekf, mix_result, fs_decision, arm_status)));
            (void)timer.end_cycle(false);

            assert(edge_decision.evaluated_count == EdgeHandlers::registered_edge_case_count);
            assert(edge_decision.severity == Research::EdgeSeverity::Nominal);
            assert(safety_decision.safe_state_verified);
            assert(sensor_result.accepted);
            assert(mix_result.valid);
            cycle_times_ns[i] = timer.telemetry().last_exec_ns;
        }
        loop_allocations = alloc_guard.allocations();
    }

    assert(loop_allocations == 0ULL);
    blackbox.stop();
    assert(blackbox.written_frames() == iterations);
    std::remove("latency_5khz_blackbox.bin");

    std::sort(cycle_times_ns.begin(), cycle_times_ns.end());
    const std::uint64_t total_ns = std::accumulate(
        cycle_times_ns.begin(), cycle_times_ns.end(), std::uint64_t{0});
    const std::uint64_t average_ns = total_ns / iterations;
    const std::uint64_t p99_ns = cycle_times_ns[(iterations * 99) / 100 - 1];
    const std::uint64_t max_ns = cycle_times_ns.back();
    std::cout << "SIL 5kHz fast loop (zero-alloc=" << loop_allocations
              << "): avg=" << average_ns / 1000.0
              << " us, p99=" << p99_ns / 1000.0
              << " us, max=" << max_ns / 1000.0
              << " us, budget=" << budget_ns / 1000.0 << " us\n";
    assert(average_ns <= budget_ns);
    assert(p99_ns <= budget_ns);

    // Verify MonotonicLoopTimer paces accurately and records cycle overruns when work exceeds budget.
    Platform::MonotonicLoopTimer overrun_timer;
    assert(overrun_timer.configure(50000ULL)); // 50 us budget
    overrun_timer.start();
    overrun_timer.begin_cycle();
    const std::uint64_t spin_until = Platform::MonotonicLoopTimer::monotonic_now_ns() + 120000ULL;
    while (Platform::MonotonicLoopTimer::monotonic_now_ns() < spin_until) {
    }
    assert(!overrun_timer.end_cycle(false));
    assert(overrun_timer.telemetry().overrun_cycles == 1ULL);
    assert(overrun_timer.telemetry().consecutive_overruns == 1ULL);
    assert(overrun_timer.telemetry().last_cycle_overran);
    return 0;
}
