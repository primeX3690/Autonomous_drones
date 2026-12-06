#include "failure_modes/safety_registry.hpp"

#include <string_view>

namespace FailureModes {
namespace {
constexpr FailSafeDescriptor fails[fail_safe_policy_count] = {
    {1,  "Processor heartbeat timeout",       "No valid heartbeat within configured software timeout", FailSafeAction::RecommendSafeHold},
    {2,  "Primary bus integrity failure",      "Software integrity check failed for a data channel",    FailSafeAction::IsolateLogicalDataSource},
    {3,  "Scheduler deadline overrun",        "Measured task completion exceeded configured deadline", FailSafeAction::InvalidateTiming},
    {4,  "All primary sensors stale",          "No fresh primary sensor observation available",         FailSafeAction::InvalidateStateEstimate},
    {5,  "Power bus undervoltage",             "Power monitor reports undervoltage condition",          FailSafeAction::ShedSimulatedLoad},
    {6,  "Actuator feedback disagreement",     "Feedback does not agree with expected test response", FailSafeAction::InhibitSimulatedOutput},
    {7,  "Unrecoverable structural-health flag","Structural monitor reports a critical condition",     FailSafeAction::StopSimulation},
    {8,  "Invalid numeric input / NaN",        "Input contains NaN, infinity, or invalid range",        FailSafeAction::RejectInput},
    {9,  "Telemetry age exceeded",             "Telemetry is older than configured data-age limit",    FailSafeAction::MarkTelemetryStale},
    {10, "Clock synchronization loss",         "Clock offset or monotonicity check failed",             FailSafeAction::InvalidateTimeFusion},
    {11, "Authentication failure",             "Packet authentication or integrity verification failed",FailSafeAction::RejectUnauthenticatedPacket},
    {12, "Memory/resource threshold exceeded", "Process resource guard reached configured limit",      FailSafeAction::ApplySoftwareBackpressure},
    {13, "Configuration/version mismatch",     "Build, schema, or platform profile version mismatch", FailSafeAction::RefuseStartup},
    {14, "Thermal limit exceeded",              "Thermal monitor exceeded configured research limit",   FailSafeAction::RecommendSafeHold},
    {15, "Watchdog self-test failure",          "Watchdog self-test did not pass",                       FailSafeAction::RequireMaintenanceReview}
};

constexpr std::array<std::uint32_t, fail_safe_policy_count> propagated_by_policy{{
    (1u << 2),                    // heartbeat -> scheduler deadline
    (1u << 3),                    // bus integrity -> sensor availability
    (1u << 8),                    // scheduler deadline -> telemetry age
    0u,
    (1u << 5) | (1u << 11),      // power -> actuator feedback and resource guard
    0u,
    0u,
    (1u << 3),                    // invalid numeric -> sensor estimate
    (1u << 3),                    // stale telemetry -> sensor availability
    (1u << 3) | (1u << 8),       // clock loss -> sensor and telemetry freshness
    (1u << 1),                    // authentication -> channel integrity
    (1u << 2),                    // resource pressure -> scheduler deadline
    (1u << 14),                   // configuration mismatch -> watchdog gate
    (1u << 11),                   // thermal limit -> resource guard
    (1u << 0)                     // watchdog self-test -> heartbeat
}};

const FailSafeDescriptor* find_fail(std::uint32_t id) {
    for (const auto& item : fails) if (item.id == id) return &item;
    return nullptr;
}

bool requires_hold(FailSafeAction action) {
    switch (action) {
        case FailSafeAction::RecommendSafeHold:
        case FailSafeAction::IsolateLogicalDataSource:
        case FailSafeAction::InvalidateTiming:
        case FailSafeAction::InvalidateStateEstimate:
        case FailSafeAction::ShedSimulatedLoad:
        case FailSafeAction::InhibitSimulatedOutput:
        case FailSafeAction::StopSimulation:
        case FailSafeAction::MarkTelemetryStale:
        case FailSafeAction::InvalidateTimeFusion:
        case FailSafeAction::RefuseStartup:
        case FailSafeAction::RequireMaintenanceReview:
            return true;
        default: return false;
    }
}
}

SafetyInputs::SafetyInputs() { input_valid.fill(true); }

const FailSafeDescriptor* fail_safe_catalog(std::uint32_t& count) {
    count = static_cast<std::uint32_t>(fail_safe_policy_count);
    return fails;
}

bool fail_safe_registry_valid() {
    for (std::size_t i = 0; i < fail_safe_policy_count; ++i) {
        if (fails[i].id != i + 1 || fails[i].name == nullptr ||
            fails[i].name[0] == '\0' || fails[i].fault_description == nullptr ||
            fails[i].fault_description[0] == '\0' ||
            fails[i].action == FailSafeAction::NoAction) return false;
        for (std::size_t j = i + 1; j < fail_safe_policy_count; ++j) {
            if (std::string_view(fails[i].name) == fails[j].name) return false;
        }
    }
    return true;
}

FailSafeResult evaluate_fail_safe(std::uint32_t id, bool fault_present, bool input_valid) {
    const auto* descriptor = find_fail(id);
    if (!descriptor) return {id, false, true, FailSafeAction::RefuseStartup, false, "Unknown fail-safe ID; fail closed"};
    if (!input_valid) return {id, false, true, FailSafeAction::RefuseStartup, false, "Fail-safe input invalid; fail closed"};
    if (!fault_present) return {id, false, false, FailSafeAction::NoAction, true, "No fault asserted"};
    return {id, true, requires_hold(descriptor->action), descriptor->action, true,
            "Fault asserted; apply software-only response and require review as configured"};
}

SafetyDecision SafetySupervisor::evaluate(const SafetyInputs& inputs) {
    SafetyDecision decision;
    for (std::size_t i = 0; i < fail_safe_policy_count; ++i) {
        if (!inputs.input_valid[i]) {
            decision.invalid_input_mask |= (1u << i);
        }
        if (inputs.fault_present[i] && inputs.input_valid[i]) {
            decision.active_fault_mask |= (1u << i);
        }
    }
    for (std::size_t i = 0; i < fail_safe_policy_count; ++i) {
        if ((decision.active_fault_mask & (1u << i)) != 0) {
            decision.propagated_fault_mask |= propagated_by_policy[i];
        }
    }
    decision.propagated_fault_mask &= ~decision.active_fault_mask;
    decision.effective_fault_mask = decision.active_fault_mask |
                                    decision.propagated_fault_mask;

    bool any_fault = false;
    bool stop_simulation = false;
    bool startup_inhibit = false;
    bool safe_hold = false;
    for (std::size_t i = 0; i < fail_safe_policy_count; ++i) {
        const std::uint32_t id = static_cast<std::uint32_t>(i + 1);
        const bool triggered = (decision.effective_fault_mask & (1u << i)) != 0;
        const auto result = evaluate_fail_safe(id, triggered, inputs.input_valid[i]);
        decision.results[i] = result;
        if (!result.triggered) continue;
        any_fault = true;
        if (id == 7) stop_simulation = true;
        if (id == 13 || id == 15) startup_inhibit = true;
        if (result.safe_hold_recommended) safe_hold = true;
    }

    for (std::size_t i = 0; i < fail_safe_policy_count; ++i) {
        if (!decision.results[i].triggered) continue;
        for (std::size_t j = i + 1; j < fail_safe_policy_count; ++j) {
            if (decision.results[j].triggered &&
                decision.results[i].action != decision.results[j].action) {
                decision.policy_conflict_mask |= (1u << i) | (1u << j);
            }
        }
    }

    if (decision.invalid_input_mask != 0 || startup_inhibit) {
        latched_ = true;
        latched_state_ = SupervisorState::StartupInhibited;
        decision.summary = decision.invalid_input_mask != 0 ? "Invalid safety-monitor input; simulation startup inhibited" :
                                           "Configuration/watchdog gate failed; simulation startup inhibited";
    } else if (stop_simulation) {
        latched_ = true;
        latched_state_ = SupervisorState::SimulationStopped;
        decision.summary = "Critical structural-health condition; simulation stopped for engineering review";
    } else if (safe_hold || any_fault) {
        latched_ = true;
        latched_state_ = SupervisorState::SafeHoldLatched;
        decision.summary = "Safety fault detected; software safe-hold is latched pending authorized review";
    } else if (latched_) {
        decision.summary = "No active fault, but prior safe state remains latched until authorized reset";
    }

    if (latched_) {
        decision.state = latched_state_;
        decision.reset_required = true;
    } else if (any_fault) {
        decision.state = SupervisorState::Degraded;
    }
    current_unsafe_mask_ = decision.effective_fault_mask |
                           decision.invalid_input_mask;
    decision.safe_state_verified = verify_safe_state(decision);
    decision.event_sequence = next_event_sequence_++;
    if (event_count_ == safety_event_log_capacity) {
        for (std::size_t i = 1; i < event_count_; ++i) events_[i - 1] = events_[i];
        --event_count_;
    }
    events_[event_count_++] = {
        decision.event_sequence,
        decision.active_fault_mask,
        decision.propagated_fault_mask,
        decision.invalid_input_mask,
        decision.policy_conflict_mask,
        decision.state,
        decision.safe_state_verified
    };
    return decision;
}

bool SafetySupervisor::verify_safe_state(const SafetyDecision& decision) const {
    if (decision.reset_required !=
        (decision.state == SupervisorState::SafeHoldLatched ||
         decision.state == SupervisorState::SimulationStopped ||
         decision.state == SupervisorState::StartupInhibited)) return false;
    if (decision.invalid_input_mask != 0 &&
        decision.state != SupervisorState::StartupInhibited) return false;
    if (decision.effective_fault_mask != 0 &&
        decision.state == SupervisorState::ReadyForSimulation) return false;
    const bool startup_policy = (decision.effective_fault_mask &
                                 ((1u << 12) | (1u << 14))) != 0;
    if (startup_policy && decision.state != SupervisorState::StartupInhibited) return false;
    const bool stop_policy = (decision.effective_fault_mask & (1u << 6)) != 0;
    if (stop_policy && !startup_policy && decision.invalid_input_mask == 0 &&
        decision.state != SupervisorState::SimulationStopped) return false;
    if (latched_ && decision.state != latched_state_) return false;
    return true;
}

bool SafetySupervisor::acknowledge_reset(bool maintenance_authorized, bool all_faults_cleared) {
    if (!latched_ || !maintenance_authorized || !all_faults_cleared ||
        current_unsafe_mask_ != 0) return false;
    latched_ = false;
    latched_state_ = SupervisorState::SafeHoldLatched;
    return true;
}

const SafetyEvent* SafetySupervisor::event_log(std::size_t& count) const {
    count = event_count_;
    return events_.data();
}

} // namespace FailureModes
