#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/decision_engine/engine.hpp"
#include "edge_handlers/edge_case_adapters.hpp"
#include "failure_modes/safety_registry.hpp"
#include "safety_independent/independent_monitor.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <numeric>

int main() {
    constexpr std::size_t iterations = 2000;
    constexpr std::uint64_t budget_ns = 200000;
    CoreAI::DecisionEngine decision_engine;
    decision_engine.init();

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

    for (std::size_t i = 0; i < iterations; ++i) {
        const auto start = std::chrono::steady_clock::now();
        decision_engine.evaluate_tactical_state();
        const auto edge_decision = edge_runtime.evaluate(edge_inputs);
        const auto safety_decision = safety_supervisor.evaluate(safety_inputs);
        const auto timestamp = static_cast<std::uint64_t>(i + 1);
        const auto sensor_result = sensor_monitor.validate(
            {1, static_cast<std::uint64_t>(i + 1), timestamp, 12.5, true, true},
            sensor_limits, timestamp);
        const auto end = std::chrono::steady_clock::now();

        assert(edge_decision.evaluated_count == EdgeHandlers::registered_edge_case_count);
        assert(edge_decision.severity == Research::EdgeSeverity::Nominal);
        assert(safety_decision.safe_state_verified);
        assert(sensor_result.accepted);
        cycle_times_ns[i] = static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count());
    }

    std::sort(cycle_times_ns.begin(), cycle_times_ns.end());
    const std::uint64_t total_ns = std::accumulate(
        cycle_times_ns.begin(), cycle_times_ns.end(), std::uint64_t{0});
    const std::uint64_t average_ns = total_ns / iterations;
    const std::uint64_t p99_ns = cycle_times_ns[(iterations * 99) / 100 - 1];
    const std::uint64_t max_ns = cycle_times_ns.back();
    std::cout << "SIL aggregate loop: avg=" << average_ns / 1000.0
              << " us, p99=" << p99_ns / 1000.0
              << " us, max=" << max_ns / 1000.0
              << " us, budget=" << budget_ns / 1000.0 << " us\n";
    assert(average_ns <= budget_ns);
    assert(p99_ns <= budget_ns);
    return 0;
}
