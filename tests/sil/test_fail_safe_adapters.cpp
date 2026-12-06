#ifdef NDEBUG
#undef NDEBUG
#endif
#include "failure_modes/fail_safe_adapters.hpp"
#include <cassert>
#include <cstddef>
int main() {
    std::size_t count = 0;
    const auto* policies = FailureModes::fail_safe_adapter_catalog(count);
    assert(policies && count == FailureModes::fail_safe_policy_count);
    assert(FailureModes::fail_safe_registry_valid());
    for (std::size_t i = 0; i < count; ++i) {
        assert(policies[i].id == i + 1);
        assert(policies[i].evaluate != nullptr);
        FailureModes::FailSafeResult result{};
        assert(FailureModes::evaluate_registered_fail_safe(policies[i].id, true, true, result));
        assert(result.triggered && result.id == policies[i].id);
    }
    FailureModes::FailSafeResult unknown{};
    assert(!FailureModes::evaluate_registered_fail_safe(99, true, true, unknown));
    return 0;
}
