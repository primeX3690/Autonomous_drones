#include "failure_modes/fail_safe_adapters.hpp"
namespace FailureModes {
// Software integrity policy adapter for fail-safe ID 12.
FailSafeResult handle_fail_safe_12(bool fault_present, bool input_valid) {
    return evaluate_fail_safe(12u, fault_present, input_valid);
}
} // namespace FailureModes
