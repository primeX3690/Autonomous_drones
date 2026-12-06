#ifndef PLATFORM_TELEMETRY_FRAME_CODEC_HPP
#define PLATFORM_TELEMETRY_FRAME_CODEC_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace Platform {

inline constexpr std::size_t telemetry_frame_wire_size = 28U;

struct TelemetryFramePacket {
    std::uint32_t sequence{0U};
    double timestamp_s{0.0};
    double temperature_c{0.0};
    double bus_voltage_v{0.0};
    double snr_db{0.0};
    bool simulation_only{true};
};

class TelemetryFrameCodec {
public:
    bool encode(const TelemetryFramePacket& packet,
                std::array<std::uint8_t, telemetry_frame_wire_size>& output) const;
    bool decode(const std::uint8_t* input, std::size_t input_size,
                TelemetryFramePacket& packet) const;
};

} // namespace Platform

#endif
