#ifndef SAFETY_REGISTRY_HPP
#define SAFETY_REGISTRY_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace FailureModes {

inline constexpr std::size_t fail_safe_policy_count = 15;
inline constexpr std::size_t safety_event_log_capacity = 128;

enum class FailSafeAction : std::uint8_t {
    NoAction,
    RejectInput,
    IsolateLogicalDataSource,
    InvalidateTiming,
    InvalidateStateEstimate,
    ShedSimulatedLoad,
    InhibitSimulatedOutput,
    StopSimulation,
    MarkTelemetryStale,
    InvalidateTimeFusion,
    RejectUnauthenticatedPacket,
    ApplySoftwareBackpressure,
    RefuseStartup,
    RecommendSafeHold,
    RequireMaintenanceReview
};

enum class SupervisorState : std::uint8_t {
    ReadyForSimulation,
    Degraded,
    SafeHoldLatched,
    SimulationStopped,
    StartupInhibited
};

struct FailSafeDescriptor {
    std::uint32_t id;
    const char* name;
    const char* fault_description;
    FailSafeAction action;
};

struct FailSafeResult {
    std::uint32_t id{0};
    bool triggered{false};
    bool safe_hold_recommended{false};
    FailSafeAction action{FailSafeAction::NoAction};
    bool input_valid{true};
    const char* reason{"No fault asserted"};
};

const FailSafeDescriptor* fail_safe_catalog(std::uint32_t& count);
bool fail_safe_registry_valid();
FailSafeResult evaluate_fail_safe(std::uint32_t id, bool fault_present, bool input_valid);

struct SafetyInputs {
    std::array<bool, fail_safe_policy_count> fault_present{};
    std::array<bool, fail_safe_policy_count> input_valid{};
    SafetyInputs();
};

struct SafetyDecision {
    SupervisorState state{SupervisorState::ReadyForSimulation};
    std::uint32_t active_fault_mask{0};
    std::uint32_t propagated_fault_mask{0};
    std::uint32_t effective_fault_mask{0};
    std::uint32_t invalid_input_mask{0};
    std::uint32_t policy_conflict_mask{0};
    bool reset_required{false};
    bool safe_state_verified{false};
    std::uint64_t event_sequence{0};
    std::array<FailSafeResult, fail_safe_policy_count> results{};
    const char* summary{"All software safety monitors nominal"};
};

struct SafetyEvent {
    std::uint64_t sequence{0};
    std::uint32_t active_fault_mask{0};
    std::uint32_t propagated_fault_mask{0};
    std::uint32_t invalid_input_mask{0};
    std::uint32_t policy_conflict_mask{0};
    SupervisorState state{SupervisorState::ReadyForSimulation};
    bool safe_state_verified{false};
};

// Software-only supervisor. Outputs are recommendations/inhibits inside this
// research process; this class has no physical actuator, bus-switch, or flight-control API.
class SafetySupervisor {
public:
    SafetyDecision evaluate(const SafetyInputs& inputs);
    bool verify_safe_state(const SafetyDecision& decision) const;
    bool acknowledge_reset(bool maintenance_authorized, bool all_faults_cleared);
    bool is_latched() const { return latched_; }
    const SafetyEvent* event_log(std::size_t& count) const;
private:
    bool latched_{false};
    SupervisorState latched_state_{SupervisorState::SafeHoldLatched};
    std::uint32_t current_unsafe_mask_{0};
    std::uint64_t next_event_sequence_{1};
    std::array<SafetyEvent, safety_event_log_capacity> events_{};
    std::size_t event_count_{0};
};

} // namespace FailureModes
#endif
