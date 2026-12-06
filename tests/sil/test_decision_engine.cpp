#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/decision_engine/engine.hpp"
#include <cassert>
#include <cmath>
int main() {
    CoreAI::DecisionEngine engine;
    engine.init();
    auto ready = engine.evaluate_research_state({});
    assert(ready.state == CoreAI::ResearchDecisionState::READY);
    assert(ready.simulation_may_continue && !ready.human_review_required);
    auto degraded = engine.evaluate_research_state({true, true, true, true, true, 0.15});
    assert(degraded.state == CoreAI::ResearchDecisionState::DEGRADED);
    assert(degraded.simulation_may_continue && degraded.human_review_required);
    auto hold = engine.evaluate_research_state({false, true, true, true, true, 0.8});
    assert(hold.state == CoreAI::ResearchDecisionState::SAFE_HOLD);
    assert(!hold.simulation_may_continue && hold.human_review_required);
    auto abort = engine.evaluate_research_state({true, true, true, false, true, 0.8});
    assert(abort.state == CoreAI::ResearchDecisionState::ABORT_REVIEW);
    assert(!abort.simulation_may_continue && abort.human_review_required);
    auto invalid = engine.evaluate_research_state({true, true, true, true, true, NAN});
    assert(invalid.state == CoreAI::ResearchDecisionState::SAFE_HOLD);
    assert(invalid.sequence == 5);
    assert(invalid.reason_code == CoreAI::ResearchDecisionReason::INVALID_INPUT);
    assert(engine.trace_count() == 5U);
    CoreAI::DecisionTraceEntry trace{};
    assert(engine.trace_at(0U, trace));
    assert(trace.sequence == 1U);
    assert(trace.reason_code == CoreAI::ResearchDecisionReason::NOMINAL);
    assert(!engine.trace_at(engine.trace_count(), trace));

    CoreAI::ResearchDecisionInputs uncertain;
    uncertain.state_uncertainty_fraction = 0.85;
    auto uncertainty_decision = engine.evaluate_research_state(uncertain);
    assert(uncertainty_decision.state == CoreAI::ResearchDecisionState::DEGRADED);
    assert(uncertainty_decision.reason_code == CoreAI::ResearchDecisionReason::HIGH_UNCERTAINTY);
    assert(uncertainty_decision.state_uncertainty_fraction == 0.85);

    CoreAI::ResearchDecisionInputs runtime_failure;
    runtime_failure.runtime_budget_valid = false;
    auto runtime_decision = engine.evaluate_research_state(runtime_failure);
    assert(runtime_decision.state == CoreAI::ResearchDecisionState::SAFE_HOLD);
    assert(runtime_decision.reason_code == CoreAI::ResearchDecisionReason::RUNTIME_BUDGET_INVALID);

    CoreAI::ResearchDecisionInputs high_priority;
    high_priority.mission_priority = CoreAI::ResearchMissionPriority::HIGH;
    auto priority_decision = engine.evaluate_research_state(high_priority);
    assert(priority_decision.state == CoreAI::ResearchDecisionState::READY);
    assert(priority_decision.human_review_required);
    assert(priority_decision.reason_code == CoreAI::ResearchDecisionReason::ELEVATED_PRIORITY_REVIEW);

    CoreAI::ResearchDecisionInputs resource_pressure;
    resource_pressure.resource_pressure_fraction = 0.80;
    auto resource_decision = engine.evaluate_research_state(resource_pressure);
    assert(resource_decision.state == CoreAI::ResearchDecisionState::DEGRADED);
    assert(resource_decision.reason_code == CoreAI::ResearchDecisionReason::RESOURCE_PRESSURE);

    resource_pressure.resource_pressure_fraction = 0.96;
    auto resource_fallback = engine.evaluate_research_state(resource_pressure);
    assert(resource_fallback.state == CoreAI::ResearchDecisionState::SAFE_HOLD);
    assert(!resource_fallback.simulation_may_continue);

    for (std::size_t i = 0; i < CoreAI::DecisionEngine::trace_capacity + 3U; ++i) {
        engine.evaluate_research_state({});
    }
    assert(engine.trace_count() == CoreAI::DecisionEngine::trace_capacity);
    assert(engine.trace_at(0U, trace));
    assert(trace.sequence == engine.tick_count() - CoreAI::DecisionEngine::trace_capacity + 1U);
    engine.evaluate_tactical_state();
    assert(engine.tick_count() == 5U + 5U +
           CoreAI::DecisionEngine::trace_capacity + 3U + 1U);
    return 0;
}
