#ifndef EDGE_CASE_ADAPTERS_HPP
#define EDGE_CASE_ADAPTERS_HPP
#include "research/edge_case_monitor.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>
namespace EdgeHandlers {
inline constexpr std::size_t registered_edge_case_count = 34;
inline constexpr std::size_t edge_case_event_log_capacity = 256;
using Handler = Research::EdgeCaseResult (*)(const Research::EdgeCaseInput&);
struct HandlerDescriptor {
    std::uint32_t id;
    const char* source_adapter;
    Handler evaluate;
    const char* domain{nullptr};
};
Research::EdgeCaseResult handle_edge_case_01(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_02(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_03(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_04(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_05(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_06(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_07(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_08(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_09(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_10(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_11(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_12(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_13(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_14(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_15(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_16(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_17(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_18(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_19(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_20(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_21(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_22(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_23(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_24(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_25(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_26(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_27(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_28(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_29(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_30(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_31(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_32(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_33(const Research::EdgeCaseInput& input);
Research::EdgeCaseResult handle_edge_case_34(const Research::EdgeCaseInput& input);
const HandlerDescriptor* edge_case_handler_catalog(std::size_t& count);
bool evaluate_registered_edge_case(std::uint32_t id, const Research::EdgeCaseInput& input, Research::EdgeCaseResult& output);
bool edge_case_registry_valid();
void init_all_handlers();

struct EdgeCaseActivation {
    std::uint32_t id{0};
    Research::EdgeCaseInput input{};
};

enum class EdgeRecoveryState : std::uint8_t {
    Monitoring,
    Advisory,
    SubsystemDegraded,
    ObservationRejected,
    SafeHoldRecommended,
    SimulationStopRecommended
};

struct EdgeCaseEvent {
    std::uint64_t sequence{0};
    std::uint32_t id{0};
    const char* domain{"unknown"};
    Research::EdgeCaseResult result{};
};

struct EdgeCaseBatchDecision {
    std::uint64_t event_sequence{0};
    std::uint64_t active_edge_mask{0};
    std::size_t evaluated_count{0};
    std::size_t interaction_count{0};
    double combined_risk_score{0.0};
    Research::EdgeSeverity severity{Research::EdgeSeverity::Nominal};
    Research::EdgeResponse response{Research::EdgeResponse::ObserveOnly};
    EdgeRecoveryState recovery{EdgeRecoveryState::Monitoring};
    bool interaction_detected{false};
    bool interaction_escalated{false};
    bool safe_hold_recommended{false};
};

class EdgeCaseRuntime {
public:
    EdgeCaseBatchDecision evaluate(std::span<const EdgeCaseActivation> activations);
    std::size_t event_count() const { return ring_count_; }
    bool event_at(std::size_t chronological_index, EdgeCaseEvent& entry) const;
    // Legacy view accessor for offline inspection/tests; evaluate() never allocates.
    const std::vector<EdgeCaseEvent>& event_log() const;
private:
    std::uint64_t next_event_sequence_{1};
    std::array<EdgeCaseEvent, edge_case_event_log_capacity> ring_log_{};
    std::size_t ring_next_{0};
    std::size_t ring_count_{0};
    mutable std::vector<EdgeCaseEvent> legacy_event_log_cache_;
};
}
#endif
