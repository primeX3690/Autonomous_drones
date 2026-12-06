#include "failure_modes/fail_safe_adapters.hpp"
#include <array>
namespace FailureModes {
namespace {
constexpr std::array<PolicyAdapterDescriptor, 15> policies{{
    PolicyAdapterDescriptor{1u, "hardware_deadlock", &handle_fail_safe_01},
    PolicyAdapterDescriptor{2u, "bus_isolation", &handle_fail_safe_02},
    PolicyAdapterDescriptor{3u, "rtos_panic", &handle_fail_safe_03},
    PolicyAdapterDescriptor{4u, "sensor_blackout", &handle_fail_safe_04},
    PolicyAdapterDescriptor{5u, "power_grid_trip", &handle_fail_safe_05},
    PolicyAdapterDescriptor{6u, "actuator_seizure", &handle_fail_safe_06},
    PolicyAdapterDescriptor{7u, "safe_abort_guide", &handle_fail_safe_07},
    PolicyAdapterDescriptor{8u, "invalid_numeric", &handle_fail_safe_08},
    PolicyAdapterDescriptor{9u, "telemetry_age", &handle_fail_safe_09},
    PolicyAdapterDescriptor{10u, "clock_sync", &handle_fail_safe_10},
    PolicyAdapterDescriptor{11u, "authentication", &handle_fail_safe_11},
    PolicyAdapterDescriptor{12u, "resource_guard", &handle_fail_safe_12},
    PolicyAdapterDescriptor{13u, "configuration_gate", &handle_fail_safe_13},
    PolicyAdapterDescriptor{14u, "thermal_limit", &handle_fail_safe_14},
    PolicyAdapterDescriptor{15u, "watchdog_selftest", &handle_fail_safe_15},
}};
}
const PolicyAdapterDescriptor* fail_safe_adapter_catalog(std::size_t& count) { count = policies.size(); return policies.data(); }
bool evaluate_registered_fail_safe(std::uint32_t id, bool fault_present, bool input_valid, FailSafeResult& output) {
    for (const auto& policy : policies) {
        if (policy.id == id) { output = policy.evaluate(fault_present, input_valid); return true; }
    }
    return false;
}
void init_fail_safe_adapters() { /* Static descriptor table; no hardware initialization. */ }
} // namespace FailureModes
