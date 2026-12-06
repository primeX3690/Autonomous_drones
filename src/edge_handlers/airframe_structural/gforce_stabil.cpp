#include "edge_handlers/edge_case_adapters.hpp"
namespace EdgeHandlers {
// Diagnostic adapter for registered scenario 8; no physical or mission-control output.
Research::EdgeCaseResult handle_edge_case_08(const Research::EdgeCaseInput& input) {
    return Research::evaluate_edge_case(8u, input);
}
} // namespace EdgeHandlers
