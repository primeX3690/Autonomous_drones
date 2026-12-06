#ifdef NDEBUG
#undef NDEBUG
#endif
#include "failure_modes/safety_registry.hpp"
#include <cassert>
#include <cstdint>
int main() {
    std::uint32_t count = 0;
    const auto* catalog = FailureModes::fail_safe_catalog(count);
    assert(catalog && count == FailureModes::fail_safe_policy_count);
    assert(FailureModes::fail_safe_registry_valid());
    for (std::uint32_t i = 0; i < count; ++i) {
        assert(catalog[i].id == i + 1);
        const auto clear = FailureModes::evaluate_fail_safe(catalog[i].id, false, true);
        assert(!clear.triggered && !clear.safe_hold_recommended);
        const auto fault = FailureModes::evaluate_fail_safe(catalog[i].id, true, true);
        assert(fault.triggered && fault.action != FailureModes::FailSafeAction::NoAction);
        const auto invalid = FailureModes::evaluate_fail_safe(catalog[i].id, true, false);
        assert(!invalid.triggered && invalid.safe_hold_recommended);

        FailureModes::SafetySupervisor individual;
        FailureModes::SafetyInputs injected;
        injected.fault_present[i] = true;
        const auto decision = individual.evaluate(injected);
        assert(decision.active_fault_mask == (1u << i));
        assert(decision.effective_fault_mask ==
               (decision.active_fault_mask | decision.propagated_fault_mask));
        assert(decision.safe_state_verified);
        assert(individual.verify_safe_state(decision));
        assert(decision.reset_required);
        const auto expected_state = i == 6
            ? FailureModes::SupervisorState::SimulationStopped
            : (i == 12 || i == 14
                ? FailureModes::SupervisorState::StartupInhibited
                : FailureModes::SupervisorState::SafeHoldLatched);
        assert(decision.state == expected_state);
        std::size_t event_count = 0;
        const auto* events = individual.event_log(event_count);
        assert(events && event_count == 1);
        assert(events[0].sequence == decision.event_sequence);
        assert(events[0].safe_state_verified);
        assert(!individual.acknowledge_reset(true, true));
    }
    auto unknown = FailureModes::evaluate_fail_safe(99, false, true);
    assert(unknown.safe_hold_recommended && !unknown.input_valid);

    FailureModes::SafetySupervisor supervisor;
    FailureModes::SafetyInputs inputs;
    auto normal = supervisor.evaluate(inputs);
    assert(normal.state == FailureModes::SupervisorState::ReadyForSimulation);
    assert(!normal.reset_required && !supervisor.is_latched());

    inputs.fault_present[0] = true; // heartbeat timeout
    auto hold = supervisor.evaluate(inputs);
    assert(hold.state == FailureModes::SupervisorState::SafeHoldLatched);
    assert(hold.reset_required && supervisor.is_latched());
    assert(hold.propagated_fault_mask == (1u << 2));
    assert(hold.safe_state_verified);
    assert(!supervisor.acknowledge_reset(true, true));
    inputs.fault_present[0] = false;
    auto still_latched = supervisor.evaluate(inputs);
    assert(still_latched.state == FailureModes::SupervisorState::SafeHoldLatched);
    assert(!supervisor.acknowledge_reset(false, true));
    assert(!supervisor.acknowledge_reset(true, false));
    assert(supervisor.acknowledge_reset(true, true));
    assert(!supervisor.is_latched());
    assert(supervisor.evaluate(inputs).state == FailureModes::SupervisorState::ReadyForSimulation);

    inputs.fault_present[6] = true; // structural-health stop
    assert(supervisor.evaluate(inputs).state == FailureModes::SupervisorState::SimulationStopped);

    FailureModes::SafetySupervisor multi_supervisor;
    FailureModes::SafetyInputs multi;
    multi.fault_present[0] = true;
    multi.fault_present[4] = true;
    multi.fault_present[10] = true;
    auto multi_result = multi_supervisor.evaluate(multi);
    assert(multi_result.active_fault_mask == ((1u << 0) | (1u << 4) | (1u << 10)));
    assert(multi_result.state == FailureModes::SupervisorState::SafeHoldLatched);
    assert(multi_result.policy_conflict_mask != 0);
    assert(multi_result.safe_state_verified);

    FailureModes::SafetySupervisor invalid_supervisor;
    FailureModes::SafetyInputs invalid_inputs;
    invalid_inputs.input_valid[2] = false;
    auto invalid_result = invalid_supervisor.evaluate(invalid_inputs);
    assert(invalid_result.state == FailureModes::SupervisorState::StartupInhibited);
    assert(invalid_result.reset_required);
    assert(invalid_result.safe_state_verified);

    FailureModes::SafetySupervisor conflicting_safety;
    FailureModes::SafetyInputs conflicting_inputs;
    conflicting_inputs.fault_present[6] = true;
    conflicting_inputs.fault_present[12] = true;
    conflicting_inputs.input_valid[1] = false;
    const auto conflicting_result = conflicting_safety.evaluate(conflicting_inputs);
    assert(conflicting_result.state == FailureModes::SupervisorState::StartupInhibited);
    assert(conflicting_result.policy_conflict_mask != 0);
    assert(conflicting_result.safe_state_verified);

    FailureModes::SafetySupervisor logged_supervisor;
    FailureModes::SafetyInputs safe_inputs;
    for (std::size_t i = 0; i < FailureModes::safety_event_log_capacity + 3; ++i) {
        logged_supervisor.evaluate(safe_inputs);
    }
    std::size_t event_count = 0;
    const auto* events = logged_supervisor.event_log(event_count);
    assert(events && event_count == FailureModes::safety_event_log_capacity);
    assert(events[event_count - 1].sequence - events[0].sequence == event_count - 1);
    return 0;
}
