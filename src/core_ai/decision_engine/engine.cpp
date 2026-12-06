#include "core_ai/decision_engine/engine.hpp"
#include <cmath>
namespace CoreAI {
namespace {
constexpr double degraded_resource_pressure = 0.75;
constexpr double safe_hold_resource_pressure = 0.95;
constexpr double degraded_uncertainty = 0.80;
constexpr double safe_hold_uncertainty = 0.98;

bool valid_priority(ResearchMissionPriority priority) {
    return priority == ResearchMissionPriority::ROUTINE ||
           priority == ResearchMissionPriority::NORMAL ||
           priority == ResearchMissionPriority::HIGH ||
           priority == ResearchMissionPriority::URGENT;
}
}

void DecisionEngine::init() {
    tick_counter_ = 0;
    trace_count_ = 0U;
    trace_next_ = 0U;
}

ResearchDecision DecisionEngine::evaluate_research_state(const ResearchDecisionInputs& inputs) {
    ResearchDecision result;
    result.sequence = ++tick_counter_;
    if (!std::isfinite(inputs.energy_reserve_fraction) ||
        inputs.energy_reserve_fraction < 0.0 || inputs.energy_reserve_fraction > 1.0 ||
        !std::isfinite(inputs.resource_pressure_fraction) ||
        inputs.resource_pressure_fraction < 0.0 || inputs.resource_pressure_fraction > 1.0 ||
        !std::isfinite(inputs.state_uncertainty_fraction) ||
        inputs.state_uncertainty_fraction < 0.0 || inputs.state_uncertainty_fraction > 1.0 ||
        !valid_priority(inputs.mission_priority)) {
        result.state = ResearchDecisionState::SAFE_HOLD;
        result.simulation_may_continue = false;
        result.human_review_required = true;
        result.reason = "Invalid decision input; research simulation held";
        result.reason_code = ResearchDecisionReason::INVALID_INPUT;
    } else if (!inputs.runtime_budget_valid) {
        result.state = ResearchDecisionState::SAFE_HOLD;
        result.simulation_may_continue = false;
        result.human_review_required = true;
        result.reason = "Runtime budget invalid; research simulation held";
        result.reason_code = ResearchDecisionReason::RUNTIME_BUDGET_INVALID;
    } else if (!inputs.structural_health_ok || !inputs.power_system_healthy) {
        result.state = ResearchDecisionState::ABORT_REVIEW;
        result.simulation_may_continue = false;
        result.human_review_required = true;
        result.reason = "Structural or power-health fault; stop simulation and request engineering review";
        result.reason_code = ResearchDecisionReason::STRUCTURAL_OR_POWER_FAULT;
    } else if (!inputs.navigation_valid || !inputs.sensor_health_valid || !inputs.communications_authenticated) {
        result.state = ResearchDecisionState::SAFE_HOLD;
        result.simulation_may_continue = false;
        result.human_review_required = true;
        result.reason = "Navigation, sensor, or authentication prerequisite invalid; hold research state";
        result.reason_code = ResearchDecisionReason::PREREQUISITE_INVALID;
    } else if (inputs.state_uncertainty_fraction >= safe_hold_uncertainty ||
               inputs.resource_pressure_fraction >= safe_hold_resource_pressure) {
        result.state = ResearchDecisionState::SAFE_HOLD;
        result.simulation_may_continue = false;
        result.human_review_required = true;
        result.reason = "Uncertainty or resource pressure exceeds the configured SIL limit";
        result.reason_code = inputs.state_uncertainty_fraction >= safe_hold_uncertainty
            ? ResearchDecisionReason::HIGH_UNCERTAINTY
            : ResearchDecisionReason::RESOURCE_PRESSURE;
    } else if (inputs.state_uncertainty_fraction >= degraded_uncertainty) {
        result.state = ResearchDecisionState::DEGRADED;
        result.human_review_required = true;
        result.reason = "State uncertainty exceeds the SIL advisory threshold";
        result.reason_code = ResearchDecisionReason::HIGH_UNCERTAINTY;
    } else if (inputs.resource_pressure_fraction >= degraded_resource_pressure) {
        result.state = ResearchDecisionState::DEGRADED;
        result.human_review_required = true;
        result.reason = "Runtime resource pressure exceeds the SIL advisory threshold";
        result.reason_code = ResearchDecisionReason::RESOURCE_PRESSURE;
    } else if (inputs.energy_reserve_fraction < 0.20) {
        result.state = ResearchDecisionState::DEGRADED;
        result.simulation_may_continue = true;
        result.human_review_required = true;
        result.reason = "Energy reserve below research advisory level; operator review required";
        result.reason_code = ResearchDecisionReason::LOW_ENERGY_RESERVE;
    } else if (inputs.mission_priority == ResearchMissionPriority::URGENT ||
               inputs.mission_priority == ResearchMissionPriority::HIGH) {
        result.human_review_required = true;
        result.reason = "Elevated-priority simulation requires operator review";
        result.reason_code = ResearchDecisionReason::ELEVATED_PRIORITY_REVIEW;
    } else {
        result.state = ResearchDecisionState::READY;
        result.reason = "Research health inputs nominal";
        result.reason_code = ResearchDecisionReason::NOMINAL;
    }
    result.mission_priority = inputs.mission_priority;
    result.state_uncertainty_fraction = inputs.state_uncertainty_fraction;
    append_trace(result);
    return result;
}

void DecisionEngine::append_trace(const ResearchDecision& decision) {
    trace_[trace_next_] = DecisionTraceEntry{
        decision.sequence,
        decision.state,
        decision.reason_code,
        decision.mission_priority,
        decision.state_uncertainty_fraction,
        decision.simulation_may_continue,
        decision.human_review_required
    };
    trace_next_ = (trace_next_ + 1U) % trace_capacity;
    if (trace_count_ < trace_capacity) ++trace_count_;
}

bool DecisionEngine::trace_at(std::size_t chronological_index, DecisionTraceEntry& entry) const {
    if (chronological_index >= trace_count_) return false;
    const std::size_t oldest = (trace_next_ + trace_capacity - trace_count_) % trace_capacity;
    entry = trace_[(oldest + chronological_index) % trace_capacity];
    return true;
}

void DecisionEngine::evaluate_tactical_state() { ++tick_counter_; }
}
