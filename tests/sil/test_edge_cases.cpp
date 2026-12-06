#ifdef NDEBUG
#undef NDEBUG
#endif
#include "research/edge_case_monitor.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
int main() {
    std::uint32_t count = 0;
    const auto* catalog = Research::edge_case_catalog(count);
    assert(catalog && count == 34);
    for (std::uint32_t i = 0; i < count; ++i) {
        const auto& d = catalog[i];
        assert(d.id == i + 1);
        assert(d.advisory_score < d.warning_score);
        assert(d.warning_score < d.critical_score);
        assert(d.critical_score <= 100.0);
        auto nominal = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{d.advisory_score - 1.0, 0.0, true, true});
        assert(nominal.input_valid && nominal.severity == Research::EdgeSeverity::Nominal);
        auto advisory_boundary = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{d.advisory_score, 0.0, true, true});
        assert(advisory_boundary.severity == Research::EdgeSeverity::Advisory);
        auto advisory = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{d.advisory_score + 0.1, 0.0, true, true});
        assert(advisory.severity == Research::EdgeSeverity::Advisory);
        auto warning_boundary = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{d.warning_score, 0.0, true, true});
        assert(warning_boundary.severity == Research::EdgeSeverity::Warning);
        auto warning = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{d.warning_score + 0.1, 0.0, true, true});
        assert(warning.anomaly_detected && warning.severity == Research::EdgeSeverity::Warning);
        auto critical_boundary = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{d.critical_score, 0.0, true, true});
        assert(critical_boundary.severity == Research::EdgeSeverity::Critical);
        auto critical = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{d.critical_score + 0.1, 0.0, true, true});
        assert(critical.anomaly_detected && critical.severity == Research::EdgeSeverity::Critical);
        auto invalid = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{NAN, 0.0, true, true});
        assert(!invalid.input_valid && invalid.recommend_safe_hold);
        auto stale = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{0.0, d.maximum_sample_age_s + 1.0, true, true});
        assert(!stale.input_valid && stale.severity == Research::EdgeSeverity::Invalid);
        if (d.authentication_required) {
            auto unauth = Research::evaluate_edge_case(d.id, Research::EdgeCaseInput{0.0, 0.0, true, false});
            assert(!unauth.input_valid && unauth.severity == Research::EdgeSeverity::Invalid);
        }
    }
    auto unknown = Research::evaluate_edge_case(999, Research::EdgeCaseInput{0.0, 0.0, true, true});
    assert(!unknown.input_valid && unknown.recommend_safe_hold);
    auto out_of_range = Research::evaluate_edge_case(1, Research::EdgeCaseInput{101.0, 0.0, true, true});
    assert(!out_of_range.input_valid);
    return 0;
}
