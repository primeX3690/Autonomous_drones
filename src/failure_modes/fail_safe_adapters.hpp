#ifndef FAIL_SAFE_ADAPTERS_HPP
#define FAIL_SAFE_ADAPTERS_HPP
#include "failure_modes/safety_registry.hpp"
#include <cstddef>
#include <cstdint>
namespace FailureModes {
using PolicyAdapter = FailSafeResult (*)(bool fault_present, bool input_valid);
struct PolicyAdapterDescriptor { std::uint32_t id; const char* source_adapter; PolicyAdapter evaluate; };
FailSafeResult handle_fail_safe_01(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_02(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_03(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_04(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_05(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_06(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_07(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_08(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_09(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_10(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_11(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_12(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_13(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_14(bool fault_present, bool input_valid);
FailSafeResult handle_fail_safe_15(bool fault_present, bool input_valid);
const PolicyAdapterDescriptor* fail_safe_adapter_catalog(std::size_t& count);
bool evaluate_registered_fail_safe(std::uint32_t id, bool fault_present, bool input_valid, FailSafeResult& output);
void init_fail_safe_adapters();
}
#endif
