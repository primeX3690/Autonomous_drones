#include "research/edge_case_monitor.hpp"
#include <cmath>

namespace Research {
namespace {
constexpr EdgeCaseDescriptor edges[] = {
    {1,  "Communication blackout",                 "communications",       "link availability / heartbeat",              25, 50, 80, 1.0, EdgeResponse::RecommendSafeHold, true},
    {2,  "GNSS integrity anomaly",                  "navigation",           "navigation integrity residual",              20, 45, 75, 0.5, EdgeResponse::RejectObservation, false},
    {3,  "RF interference / low SNR",               "communications",       "link quality degradation score",            20, 45, 75, 1.0, EdgeResponse::MarkSubsystemDegraded, false},
    {4,  "Optical link misalignment",                "optical sensing",       "optical link quality residual",              20, 45, 75, 0.5, EdgeResponse::SuppressInvalidSensorData, false},
    {5,  "Primary inertial sensor unavailable",      "sensor health",         "IMU availability and self-test",             15, 40, 70, 0.1, EdgeResponse::RecommendSafeHold, false},
    {6,  "Sensor timestamp discontinuity",          "sensor integrity",     "timestamp monotonicity residual",            15, 40, 70, 0.2, EdgeResponse::RejectObservation, false},
    {7,  "Cabin pressure anomaly",                   "environment",          "pressure-system health residual",            20, 50, 80, 1.0, EdgeResponse::RequireHumanReview, false},
    {8,  "Excessive acceleration measurement",       "structural monitoring", "acceleration envelope residual",             15, 40, 70, 0.1, EdgeResponse::RequireHumanReview, false},
    {9,  "Thermal sensor excursion",                 "thermal monitoring",   "thermal sensor health residual",             20, 45, 75, 1.0, EdgeResponse::RecommendSafeHold, false},
    {10, "Barometric altitude disagreement",         "sensor integrity",     "barometric cross-check residual",            20, 45, 75, 0.5, EdgeResponse::RejectObservation, false},
    {11, "Auxiliary bus undervoltage",               "power health",          "power-bus health residual",                  15, 40, 70, 0.2, EdgeResponse::RecommendSafeHold, false},
    {12, "Optical attenuation / fog",                "optical sensing",       "optical channel attenuation score",         25, 50, 80, 1.0, EdgeResponse::SuppressInvalidSensorData, false},
    {13, "Actuator feedback stutter",                "actuator health",       "command/feedback consistency residual",     10, 35, 65, 0.1, EdgeResponse::InhibitSimulatedOutput, false},
    {14, "Fuel-flow sensor anomaly",                 "propulsion monitoring", "fuel-flow sensor plausibility residual",     15, 40, 70, 0.5, EdgeResponse::RequireHumanReview, false},
    {15, "Payload latch / safety anomaly",           "payload safety",        "payload-interface interlock health",        10, 30, 60, 0.2, EdgeResponse::InterlockPayloadInterface, false},
    {16, "Airframe strain / trim sensor anomaly",    "structural monitoring", "strain-sensor plausibility residual",       15, 40, 70, 0.2, EdgeResponse::RequireHumanReview, false},
    {17, "Propulsion vibration / stall indicator",   "propulsion monitoring", "propulsion vibration health residual",      15, 40, 70, 0.1, EdgeResponse::RecommendSafeHold, false},
    {18, "Passive external hazard-warning input",             "passive warning",       "external warning input confidence",         25, 55, 85, 0.5, EdgeResponse::RequireHumanReview, true},
    {19, "Passive RF environment observation",                   "communications",       "passive RF environment measurement",       25, 55, 85, 1.0, EdgeResponse::ObserveOnly, false},
    {20, "Passive optical observation-quality loss",         "passive perception",    "optical observation confidence",            20, 45, 75, 0.5, EdgeResponse::MarkSubsystemDegraded, false},
    {21, "Surface icing sensor indication",          "environment",          "icing sensor confidence",                    15, 40, 70, 1.0, EdgeResponse::RequireHumanReview, false},
    {22, "Identification transponder health",        "communications",       "transponder telemetry health",              15, 40, 70, 1.0, EdgeResponse::MarkSubsystemDegraded, true},
    {23, "Engine inlet pressure transient",          "propulsion monitoring", "inlet pressure plausibility residual",      15, 40, 70, 0.2, EdgeResponse::RequireHumanReview, false},
    {24, "Electrical transient / lightning indication","power health",        "electrical transient health score",         15, 40, 70, 0.2, EdgeResponse::RecommendSafeHold, false},
    {25, "Control-surface position disagreement",    "actuator health",       "surface position feedback disagreement",  10, 35, 65, 0.1, EdgeResponse::InhibitSimulatedOutput, false},
    {26, "Wind-gust measurement excursion",          "environment",          "wind measurement envelope residual",       20, 45, 75, 0.2, EdgeResponse::RequireHumanReview, false},
    {27, "Gyroscope drift estimate",                 "navigation",           "gyro bias / drift confidence score",       20, 45, 75, 1.0, EdgeResponse::MarkSubsystemDegraded, false},
    {28, "Telemetry packet flood",                   "cyber health",         "ingress rate / queue pressure score",      15, 40, 70, 0.2, EdgeResponse::RateLimitSimulatedIngress, true},
    {29, "Optical irradiance saturation",            "optical sensing",       "optical sensor saturation score",          15, 40, 70, 0.1, EdgeResponse::SuppressInvalidSensorData, false},
    {30, "Hydraulic pressure sensor anomaly",        "actuator health",       "hydraulic sensor plausibility residual",  10, 35, 65, 0.2, EdgeResponse::InhibitSimulatedOutput, false},
    {31, "Relative separation safety threshold",     "collision safety",      "relative-separation risk score",            10, 30, 60, 0.1, EdgeResponse::RequireHumanReview, true},
    {32, "Runway surface anomaly",                   "ground safety",         "runway inspection confidence score",       15, 40, 70, 1.0, EdgeResponse::RequireHumanReview, false},
    {33, "Energy reserve depleted",                  "energy monitoring",     "energy reserve risk score",                15, 40, 70, 1.0, EdgeResponse::RecommendSafeHold, false},
    {34, "Cryptographic operation latency",          "secure telemetry",      "cryptographic service latency score",      15, 40, 70, 0.5, EdgeResponse::DisableSecureTelemetry, true}
};

const EdgeCaseDescriptor* find_edge(std::uint32_t id) {
    for (const auto& edge : edges) if (edge.id == id) return &edge;
    return nullptr;
}

bool response_requires_hold(EdgeResponse response) {
    switch (response) {
        case EdgeResponse::RecommendSafeHold:
        case EdgeResponse::InhibitSimulatedOutput:
        case EdgeResponse::StopSimulation:
        case EdgeResponse::InterlockPayloadInterface:
        case EdgeResponse::RequireHumanReview:
        case EdgeResponse::DisableSecureTelemetry:
            return true;
        default: return false;
    }
}
}

const EdgeCaseDescriptor* edge_case_catalog(std::uint32_t& count) {
    count = static_cast<std::uint32_t>(sizeof(edges) / sizeof(edges[0]));
    return edges;
}

EdgeCaseResult evaluate_edge_case(std::uint32_t id, const EdgeCaseInput& input) {
    EdgeCaseResult result;
    result.id = id;
    result.risk_score = input.risk_score;
    const auto* descriptor = find_edge(id);
    if (!descriptor) {
        result.reason = "Unknown edge-case ID; fail closed";
        return result;
    }
    if (!input.valid || !std::isfinite(input.risk_score) || input.risk_score < 0.0 || input.risk_score > 100.0 ||
        !std::isfinite(input.sample_age_s) || input.sample_age_s < 0.0 ||
        input.sample_age_s > descriptor->maximum_sample_age_s ||
        (descriptor->authentication_required && !input.authenticated)) {
        result.severity = EdgeSeverity::Invalid;
        result.response = EdgeResponse::RejectObservation;
        result.input_valid = false;
        result.anomaly_detected = true;
        result.recommend_safe_hold = true;
        result.reason = "Invalid, stale, unauthenticated, or out-of-range observation rejected";
        return result;
    }

    result.input_valid = true;
    result.response = descriptor->response;
    if (input.risk_score >= descriptor->critical_score) {
        result.severity = EdgeSeverity::Critical;
        result.anomaly_detected = true;
        result.recommend_safe_hold = response_requires_hold(descriptor->response);
        result.reason = "Critical scenario threshold exceeded; apply listed non-actuating safety response";
    } else if (input.risk_score >= descriptor->warning_score) {
        result.severity = EdgeSeverity::Warning;
        result.anomaly_detected = true;
        result.recommend_safe_hold = false;
        result.reason = "Warning threshold exceeded; mark subsystem degraded and request review";
    } else if (input.risk_score >= descriptor->advisory_score) {
        result.severity = EdgeSeverity::Advisory;
        result.anomaly_detected = true;
        result.recommend_safe_hold = false;
        result.reason = "Advisory threshold exceeded; continue monitoring";
    } else {
        result.severity = EdgeSeverity::Nominal;
        result.anomaly_detected = false;
        result.recommend_safe_hold = false;
        result.reason = "No threshold exceeded";
    }
    return result;
}

EdgeCaseResult evaluate_edge_case(std::uint32_t id, double score, bool valid) {
    return evaluate_edge_case(id, EdgeCaseInput{score, 0.0, valid, true});
}

} // namespace Research
