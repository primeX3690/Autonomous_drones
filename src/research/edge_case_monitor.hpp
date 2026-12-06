#ifndef EDGE_CASE_MONITOR_HPP
#define EDGE_CASE_MONITOR_HPP

#include <cstdint>

namespace Research {

enum class EdgeSeverity : std::uint8_t { Nominal, Advisory, Warning, Critical, Invalid };
enum class EdgeResponse : std::uint8_t {
    ObserveOnly,
    RejectObservation,
    MarkSubsystemDegraded,
    SuppressInvalidSensorData,
    InhibitSimulatedOutput,
    RecommendSafeHold,
    StopSimulation,
    InterlockPayloadInterface,
    RequireHumanReview,
    RateLimitSimulatedIngress,
    DisableSecureTelemetry
};

struct EdgeCaseDescriptor {
    std::uint32_t id;
    const char* name;
    const char* category;
    const char* measured_signal;
    double advisory_score;
    double warning_score;
    double critical_score;
    double maximum_sample_age_s;
    EdgeResponse response;
    bool authentication_required;
};

// The risk_score is a normalized 0..100 diagnostic score produced by an upstream
// scenario-specific monitor. It is NOT a flight limit or calibrated aircraft threshold.
struct EdgeCaseInput {
    double risk_score{0.0};
    double sample_age_s{0.0};
    bool valid{true};
    bool authenticated{true};
};

struct EdgeCaseResult {
    std::uint32_t id{0};
    EdgeSeverity severity{EdgeSeverity::Invalid};
    EdgeResponse response{EdgeResponse::RequireHumanReview};
    bool input_valid{false};
    bool anomaly_detected{true};
    bool recommend_safe_hold{true};
    double risk_score{0.0};
    const char* reason{"Invalid or unknown edge-case input"};
};

const EdgeCaseDescriptor* edge_case_catalog(std::uint32_t& count);
EdgeCaseResult evaluate_edge_case(std::uint32_t id, const EdgeCaseInput& input);

// Compatibility overload retained for older test/demo callers.
EdgeCaseResult evaluate_edge_case(std::uint32_t id, double normalized_risk_score, bool input_valid);

} // namespace Research
#endif
