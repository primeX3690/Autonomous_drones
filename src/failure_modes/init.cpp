#include "failure_modes/__init__.hpp"
#include "failure_modes/fail_safe_adapters.hpp"
namespace FailureModes {
void init_safety_monitors() { init_fail_safe_adapters(); }
void evaluate_hardware_integrity() { /* Hardware inspection is unavailable in host simulation. */ }
}
