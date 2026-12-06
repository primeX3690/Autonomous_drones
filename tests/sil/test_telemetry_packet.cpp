#ifdef NDEBUG
#undef NDEBUG
#endif
#include "platform/telemetry_frame_codec.hpp"
#include <array>
#include <cassert>
#include <cmath>
#include <limits>

int main() {
    Platform::TelemetryFrameCodec codec;
    Platform::TelemetryFramePacket source;
    source.sequence = 0x12345678U;
    source.timestamp_s = 12.345;
    source.temperature_c = 28.5;
    source.bus_voltage_v = 24.2;
    source.snr_db = 19.75;
    std::array<std::uint8_t, Platform::telemetry_frame_wire_size> bytes{};
    assert(codec.encode(source, bytes));
    assert(bytes.size() == 28U);
    assert(bytes[0] == 0xA7U && bytes[1] == 0x52U);
    assert(bytes[2] == 1U && bytes[3] == 1U);

    Platform::TelemetryFramePacket decoded;
    assert(codec.decode(bytes.data(), bytes.size(), decoded));
    assert(decoded.sequence == source.sequence);
    assert(std::abs(decoded.timestamp_s - 12.345) <= 0.0005);
    assert(std::abs(decoded.temperature_c - source.temperature_c) < 1e-5);
    assert(std::abs(decoded.bus_voltage_v - source.bus_voltage_v) < 1e-5);
    assert(std::abs(decoded.snr_db - source.snr_db) < 1e-5);
    assert(decoded.simulation_only);

    auto corrupted = bytes;
    corrupted[12] ^= 0x01U;
    assert(!codec.decode(corrupted.data(), corrupted.size(), decoded));
    assert(!codec.decode(bytes.data(), bytes.size() - 1U, decoded));
    assert(!codec.decode(nullptr, bytes.size(), decoded));

    source.temperature_c = std::numeric_limits<double>::quiet_NaN();
    assert(!codec.encode(source, bytes));
    source.temperature_c = 20.0;
    source.simulation_only = false;
    assert(!codec.encode(source, bytes));
    return 0;
}
