#ifdef NDEBUG
#undef NDEBUG
#endif
#include "edge_handlers/edge_case_adapters.hpp"
#include <array>
#include <cassert>
#include <cstddef>
#include <string_view>
int main() {
    std::size_t count = 0;
    const auto* handlers = EdgeHandlers::edge_case_handler_catalog(count);
    assert(handlers && count == EdgeHandlers::registered_edge_case_count);
    assert(EdgeHandlers::edge_case_registry_valid());
    std::uint32_t metadata_count = 0;
    const auto* metadata = Research::edge_case_catalog(metadata_count);
    assert(metadata && metadata_count == count);
    EdgeHandlers::EdgeCaseRuntime runtime;
    for (std::size_t i = 0; i < count; ++i) {
        assert(handlers[i].id == i + 1);
        assert(handlers[i].domain && handlers[i].domain[0] != '\0');
        assert(std::string_view(handlers[i].domain) == metadata[i].category);
        assert(handlers[i].evaluate != nullptr);
        Research::EdgeCaseResult result{};
        assert(EdgeHandlers::evaluate_registered_edge_case(handlers[i].id,
            Research::EdgeCaseInput{0.0, 0.0, true, true}, result));
        assert(result.input_valid && result.id == handlers[i].id);
        const auto critical = handlers[i].evaluate(
            Research::EdgeCaseInput{metadata[i].critical_score, 0.0, true, true});
        assert(critical.input_valid && critical.severity == Research::EdgeSeverity::Critical);
        assert(critical.response == metadata[i].response);
        const std::array< EdgeHandlers::EdgeCaseActivation, 1> activation{{
            {handlers[i].id,
             Research::EdgeCaseInput{metadata[i].critical_score, 0.0, true, true}}
        }};
        const auto decision = runtime.evaluate(activation);
        assert(decision.evaluated_count == 1);
        assert(decision.active_edge_mask == (std::uint64_t{1} << i));
        assert(decision.severity == Research::EdgeSeverity::Critical);
    }
    Research::EdgeCaseResult unknown{};
    assert(!EdgeHandlers::evaluate_registered_edge_case(999, Research::EdgeCaseInput{}, unknown));

    const std::array<EdgeHandlers::EdgeCaseActivation, 2> interacting{{
        {3, Research::EdgeCaseInput{45.0, 0.0, true, true}},
        {20, Research::EdgeCaseInput{45.0, 0.0, true, true}}
    }};
    const auto combined = runtime.evaluate(interacting);
    assert(combined.interaction_detected && combined.interaction_count == 1);
    assert(combined.interaction_escalated);
    assert(combined.severity == Research::EdgeSeverity::Critical);
    assert(combined.safe_hold_recommended);
    assert(combined.recovery == EdgeHandlers::EdgeRecoveryState::SafeHoldRecommended);
    assert(combined.active_edge_mask == ((std::uint64_t{1} << 2) |
                                         (std::uint64_t{1} << 19)));
    assert(combined.combined_risk_score == 50.0);
    assert(runtime.event_log().size() == 36);
    assert(runtime.event_log().back().sequence == combined.event_sequence);

    const std::array<EdgeHandlers::EdgeCaseActivation, 1> nominal{{
        {1, Research::EdgeCaseInput{0.0, 0.0, true, true}}
    }};
    for (std::size_t i = 0; i < 260; ++i) runtime.evaluate(nominal);
    assert(runtime.event_log().size() == EdgeHandlers::edge_case_event_log_capacity);
    assert(runtime.event_log().back().sequence - runtime.event_log().front().sequence ==
           EdgeHandlers::edge_case_event_log_capacity - 1);
    return 0;
}
