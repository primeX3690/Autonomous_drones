#ifndef DECISION_ENGINE_HPP
#define DECISION_ENGINE_HPP
#include <array>
#include <cstddef>
#include <cstdint>
namespace CoreAI {

enum class ResearchDecisionState { READY, DEGRADED, SAFE_HOLD, ABORT_REVIEW };
enum class ResearchMissionPriority : std::uint8_t { ROUTINE, NORMAL, HIGH, URGENT };
enum class ResearchDecisionReason : std::uint8_t {
    NOMINAL,
    INVALID_INPUT,
    RUNTIME_BUDGET_INVALID,
    STRUCTURAL_OR_POWER_FAULT,
    PREREQUISITE_INVALID,
    HIGH_UNCERTAINTY,
    RESOURCE_PRESSURE,
    LOW_ENERGY_RESERVE,
    ELEVATED_PRIORITY_REVIEW
};

struct ResearchDecisionInputs {
    bool navigation_valid{true};
    bool sensor_health_valid{true};
    bool communications_authenticated{true};
    bool structural_health_ok{true};
    bool power_system_healthy{true};
    double energy_reserve_fraction{1.0};
    bool runtime_budget_valid{true};
    double resource_pressure_fraction{0.0};
    double state_uncertainty_fraction{0.0};
    ResearchMissionPriority mission_priority{ResearchMissionPriority::NORMAL};
};

struct ResearchDecision {
    ResearchDecisionState state{ResearchDecisionState::READY};
    bool simulation_may_continue{true};
    bool human_review_required{false};
    std::uint32_t sequence{0};
    const char* reason{"Research inputs nominal"};
    ResearchDecisionReason reason_code{ResearchDecisionReason::NOMINAL};
    ResearchMissionPriority mission_priority{ResearchMissionPriority::NORMAL};
    double state_uncertainty_fraction{0.0};
};

struct DecisionTraceEntry {
    std::uint32_t sequence{0};
    ResearchDecisionState state{ResearchDecisionState::READY};
    ResearchDecisionReason reason_code{ResearchDecisionReason::NOMINAL};
    ResearchMissionPriority mission_priority{ResearchMissionPriority::NORMAL};
    double uncertainty_fraction{0.0};
    bool simulation_may_continue{true};
    bool human_review_required{false};
};

// Health-state assessment only. It does not plan routes or produce aircraft commands.
class DecisionEngine {
public:
    static constexpr std::size_t trace_capacity = 32U;
    void init();
    ResearchDecision evaluate_research_state(const ResearchDecisionInputs& inputs);
    std::size_t trace_count() const { return trace_count_; }
    bool trace_at(std::size_t chronological_index, DecisionTraceEntry& entry) const;
    // Legacy functional tick retained for the loop-count test; this is not an AI decision.
    void evaluate_tactical_state();
    std::uint32_t tick_count() const { return tick_counter_; }
private:
    void append_trace(const ResearchDecision& decision);
    std::uint32_t tick_counter_{0};
    std::array<DecisionTraceEntry, trace_capacity> trace_{};
    std::size_t trace_count_{0};
    std::size_t trace_next_{0};
};
}
#endif
