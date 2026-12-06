#include "failure_modes/fail_safe_adapters.hpp"
namespace FailureModes {
// Software policy adapter for fail-safe ID 4; no hardware switching or actuation.
FailSafeResult handle_fail_safe_04(bool fault_present, bool input_valid) {
    return evaluate_fail_safe(4u, fault_present, input_valid);
}
} // namespace FailureModes
