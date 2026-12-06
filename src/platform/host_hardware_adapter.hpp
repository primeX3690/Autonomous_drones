#ifndef HOST_HARDWARE_ADAPTER_HPP
#define HOST_HARDWARE_ADAPTER_HPP
#include "platform/hardware_adapter.hpp"
namespace Platform {
class HostHardwareAdapter final:public HardwareAdapter {
public: bool read_telemetry(TelemetryFrame& frame) override; bool is_simulated() const override{return true;}
private: std::uint32_t sequence_{0};
};
}
#endif
