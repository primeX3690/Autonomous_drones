#include "edge_handlers/edge_case_adapters.hpp"
namespace EdgeHandlers {
// Diagnostic adapter for registered scenario 1; no physical or mission-control output.
Research::EdgeCaseResult handle_edge_case_01(const Research::EdgeCaseInput& input) {
    return Research::evaluate_edge_case(1u, input);
}
} // namespace EdgeHandlers
