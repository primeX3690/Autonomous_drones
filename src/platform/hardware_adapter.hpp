#ifndef HARDWARE_ADAPTER_HPP
#define HARDWARE_ADAPTER_HPP
#include <cstdint>
namespace Platform {
struct TelemetryFrame { double timestamp_s{0},temperature_c{0},bus_voltage_v{0},snr_db{0}; std::uint32_t sequence{0}; };
class HardwareAdapter {
public: virtual ~HardwareAdapter()=default; virtual bool read_telemetry(TelemetryFrame& frame)=0; virtual bool is_simulated() const=0;
};
}
#endif
