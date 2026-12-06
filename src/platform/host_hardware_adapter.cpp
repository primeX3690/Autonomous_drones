#include "platform/host_hardware_adapter.hpp"
namespace Platform {
bool HostHardwareAdapter::read_telemetry(TelemetryFrame& f){
 ++sequence_;f.sequence=sequence_;f.timestamp_s=static_cast<double>(sequence_)*0.01;
 f.temperature_c=28.0;f.bus_voltage_v=24.0;f.snr_db=22.0;return true;
}
}
