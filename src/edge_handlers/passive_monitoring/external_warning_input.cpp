#include "edge_handlers/edge_case_adapters.hpp"
namespace EdgeHandlers {
// Diagnostic adapter for registered scenario 18; no physical or mission-control output.
Research::EdgeCaseResult handle_edge_case_18(const Research::EdgeCaseInput& input) {
    return Research::evaluate_edge_case(18u, input);
}
} // namespace EdgeHandlers
