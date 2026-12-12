#include "edge_handlers/edge_case_adapters.hpp"

#include <algorithm>
#include <array>
#include <string_view>

namespace EdgeHandlers {
namespace {
constexpr std::array<HandlerDescriptor, registered_edge_case_count> definitions{{
    {1u, "link_blackout", &handle_edge_case_01},
    {2u, "gps_spoof", &handle_edge_case_02},
    {3u, "rf_interference", &handle_edge_case_03},
    {4u, "optical_miss", &handle_edge_case_04},
    {5u, "secondary_accel", &handle_edge_case_05},
    {6u, "sensor_timestamp", &handle_edge_case_06},
    {7u, "cabin_press", &handle_edge_case_07},
    {8u, "gforce_stabil", &handle_edge_case_08},
    {9u, "thermal_sensor_health", &handle_edge_case_09},
    {10u, "baro_drift", &handle_edge_case_10},
    {11u, "battery_load", &handle_edge_case_11},
    {12u, "fog_blocking", &handle_edge_case_12},
    {13u, "actuator_stutter", &handle_edge_case_13},
    {14u, "fuel_leak", &handle_edge_case_14},
    {15u, "payload_interlock", &handle_edge_case_15},
    {16u, "rcs_trim", &handle_edge_case_16},
    {17u, "engine_stall", &handle_edge_case_17},
    {18u, "external_warning_input", &handle_edge_case_18},
    {19u, "rf_environment_monitor", &handle_edge_case_19},
    {20u, "passive_optical_quality", &handle_edge_case_20},
    {21u, "anti_ice", &handle_edge_case_21},
    {22u, "transponder_health", &handle_edge_case_22},
    {23u, "bird_strike", &handle_edge_case_23},
    {24u, "emp_reset", &handle_edge_case_24},
    {25u, "canard_jam", &handle_edge_case_25},
    {26u, "wind_shear", &handle_edge_case_26},
    {27u, "gyro_matrix", &handle_edge_case_27},
    {28u, "ddos_defense", &handle_edge_case_28},
    {29u, "optical_sensor_protection", &handle_edge_case_29},
    {30u, "rudder_pressure", &handle_edge_case_30},
    {31u, "swarm_deviation", &handle_edge_case_31},
    {32u, "rough_terrain", &handle_edge_case_32},
    {33u, "zero_glide", &handle_edge_case_33},
    {34u, "pre_shared_pqc", &handle_edge_case_34},
}};

const std::array<HandlerDescriptor, registered_edge_case_count>& handlers() {
    static const auto catalog = [] {
        auto enriched = definitions;
        std::uint32_t metadata_count = 0;
        const auto* metadata = Research::edge_case_catalog(metadata_count);
        for (auto& handler : enriched) {
            for (std::uint32_t i = 0; i < metadata_count; ++i) {
                if (metadata[i].id == handler.id) {
                    handler.domain = metadata[i].category;
                    break;
                }
            }
        }
        return enriched;
    }();
    return catalog;
}

int severity_rank(Research::EdgeSeverity severity) {
    return static_cast<int>(severity);
}

int response_rank(Research::EdgeResponse response) {
    switch (response) {
        case Research::EdgeResponse::StopSimulation: return 8;
        case Research::EdgeResponse::RecommendSafeHold:
        case Research::EdgeResponse::InhibitSimulatedOutput:
        case Research::EdgeResponse::InterlockPayloadInterface: return 7;
        case Research::EdgeResponse::RequireHumanReview:
        case Research::EdgeResponse::DisableSecureTelemetry: return 6;
        case Research::EdgeResponse::RejectObservation:
        case Research::EdgeResponse::SuppressInvalidSensorData: return 5;
        case Research::EdgeResponse::MarkSubsystemDegraded: return 4;
        case Research::EdgeResponse::RateLimitSimulatedIngress: return 3;
        case Research::EdgeResponse::ObserveOnly: return 1;
    }
    return 0;
}

const HandlerDescriptor* find_handler(std::uint32_t id) {
    for (const auto& handler : handlers()) {
        if (handler.id == id) return &handler;
    }
    return nullptr;
}
}

const HandlerDescriptor* edge_case_handler_catalog(std::size_t& count) {
    count = handlers().size();
    return handlers().data();
}

bool edge_case_registry_valid() {
    const auto& catalog = handlers();
    std::uint32_t metadata_count = 0;
    const auto* metadata = Research::edge_case_catalog(metadata_count);
    if (catalog.size() != registered_edge_case_count ||
        metadata == nullptr || metadata_count != registered_edge_case_count) return false;
    for (std::size_t i = 0; i < catalog.size(); ++i) {
        const auto& handler = catalog[i];
        if (handler.id != i + 1 || handler.source_adapter == nullptr ||
            handler.source_adapter[0] == '\0' || handler.evaluate == nullptr ||
            handler.domain == nullptr || handler.domain[0] == '\0') return false;
        for (std::size_t j = i + 1; j < catalog.size(); ++j) {
            if (handler.id == catalog[j].id ||
                std::string_view(handler.source_adapter) == catalog[j].source_adapter)
                return false;
        }
    }
    for (std::uint32_t i = 0; i < metadata_count; ++i) {
        if (metadata[i].id != i + 1 || metadata[i].category == nullptr ||
            metadata[i].category[0] == '\0' ||
            !(metadata[i].advisory_score < metadata[i].warning_score &&
              metadata[i].warning_score < metadata[i].critical_score &&
              metadata[i].critical_score <= 100.0)) return false;
    }
    return true;
}

bool evaluate_registered_edge_case(std::uint32_t id,
                                   const Research::EdgeCaseInput& input,
                                   Research::EdgeCaseResult& output) {
    const auto* handler = find_handler(id);
    if (handler == nullptr) return false;
    output = handler->evaluate(input);
    return true;
}

EdgeCaseBatchDecision EdgeCaseRuntime::evaluate(
    std::span<const EdgeCaseActivation> activations) {
    EdgeCaseBatchDecision decision;
    decision.evaluated_count = activations.size();
    double maximum_risk = 0.0;
    std::size_t valid_alert_count = 0;
    std::size_t active_count = 0;
    bool has_non_nominal = false;
    bool has_critical = false;

    for (const auto& activation : activations) {
        Research::EdgeCaseResult result{};
        if (!evaluate_registered_edge_case(activation.id, activation.input, result)) {
            result = Research::evaluate_edge_case(activation.id, activation.input);
        }
        const auto* descriptor = find_handler(activation.id);
        const char* domain = descriptor == nullptr ? "unknown" : descriptor->domain;
        const std::uint64_t sequence = next_event_sequence_++;
        decision.event_sequence = sequence;
        ring_log_[ring_next_] = {sequence, activation.id, domain, result};
        ring_next_ = (ring_next_ + 1U) % edge_case_event_log_capacity;
        if (ring_count_ < edge_case_event_log_capacity) ++ring_count_;

        if (result.input_valid) {
            maximum_risk = std::max(maximum_risk, result.risk_score);
        }
        if (result.severity == Research::EdgeSeverity::Nominal) continue;

        has_non_nominal = true;
        decision.safe_hold_recommended =
            decision.safe_hold_recommended || result.recommend_safe_hold;
        if (severity_rank(result.severity) > severity_rank(decision.severity)) {
            decision.severity = result.severity;
        }
        if (result.severity == Research::EdgeSeverity::Critical) has_critical = true;

        if (activation.id > 0 && activation.id <= registered_edge_case_count) {
            const std::uint64_t bit = std::uint64_t{1} << (activation.id - 1);
            if ((decision.active_edge_mask & bit) == 0) {
                decision.active_edge_mask |= bit;
                ++active_count;
                if (result.input_valid) ++valid_alert_count;
            }
        }
        if (response_rank(result.response) >
            response_rank(decision.response)) decision.response = result.response;
    }

    decision.interaction_count = active_count > 1 ? active_count - 1 : 0;
    decision.interaction_detected = decision.interaction_count > 0;
    decision.combined_risk_score = std::min(
        100.0, maximum_risk + 5.0 * static_cast<double>(decision.interaction_count));
    if (valid_alert_count > 1 && !has_critical &&
        (decision.severity == Research::EdgeSeverity::Advisory ||
         decision.severity == Research::EdgeSeverity::Warning)) {
        decision.severity = static_cast<Research::EdgeSeverity>(
            static_cast<std::uint8_t>(decision.severity) + 1u);
        decision.interaction_escalated = true;
        if (decision.severity == Research::EdgeSeverity::Critical) {
            decision.safe_hold_recommended = true;
            if (response_rank(decision.response) <
                response_rank(Research::EdgeResponse::RecommendSafeHold)) {
                decision.response = Research::EdgeResponse::RecommendSafeHold;
            }
        }
    }

    if (!has_non_nominal) {
        decision.response = Research::EdgeResponse::ObserveOnly;
        decision.severity = Research::EdgeSeverity::Nominal;
    } else if (decision.response == Research::EdgeResponse::StopSimulation) {
        decision.recovery = EdgeRecoveryState::SimulationStopRecommended;
    } else if (decision.safe_hold_recommended) {
        decision.recovery = EdgeRecoveryState::SafeHoldRecommended;
    } else if (decision.response == Research::EdgeResponse::RejectObservation ||
               decision.response == Research::EdgeResponse::SuppressInvalidSensorData) {
        decision.recovery = EdgeRecoveryState::ObservationRejected;
    } else if (decision.response == Research::EdgeResponse::MarkSubsystemDegraded ||
               decision.response == Research::EdgeResponse::RateLimitSimulatedIngress) {
        decision.recovery = EdgeRecoveryState::SubsystemDegraded;
    } else {
        decision.recovery = EdgeRecoveryState::Advisory;
    }
    return decision;
}

bool EdgeCaseRuntime::event_at(std::size_t chronological_index, EdgeCaseEvent& entry) const {
    if (chronological_index >= ring_count_) return false;
    const std::size_t oldest =
        (ring_next_ + edge_case_event_log_capacity - ring_count_) % edge_case_event_log_capacity;
    entry = ring_log_[(oldest + chronological_index) % edge_case_event_log_capacity];
    return true;
}

const std::vector<EdgeCaseEvent>& EdgeCaseRuntime::event_log() const {
    legacy_event_log_cache_.clear();
    legacy_event_log_cache_.reserve(ring_count_);
    for (std::size_t i = 0U; i < ring_count_; ++i) {
        EdgeCaseEvent entry{};
        if (event_at(i, entry)) {
            legacy_event_log_cache_.push_back(entry);
        }
    }
    return legacy_event_log_cache_;
}

void init_all_handlers() {}
} // namespace EdgeHandlers
