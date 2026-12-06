#include "platform/telemetry_frame_codec.hpp"

#include <bit>
#include <cmath>
#include <limits>

namespace Platform {
namespace {

constexpr std::uint8_t magic_first = 0xA7U;
constexpr std::uint8_t magic_second = 0x52U;
constexpr std::uint8_t format_version = 1U;
constexpr std::uint8_t simulation_flag = 1U;
constexpr std::size_t checksum_offset = 24U;

void write_u32_le(std::array<std::uint8_t, telemetry_frame_wire_size>& bytes,
                  std::size_t offset, std::uint32_t value) {
    for (std::size_t i = 0U; i < 4U; ++i) {
        bytes[offset + i] = static_cast<std::uint8_t>((value >> (i * 8U)) & 0xFFU);
    }
}

std::uint32_t read_u32_le(const std::uint8_t* bytes, std::size_t offset) {
    std::uint32_t value = 0U;
    for (std::size_t i = 0U; i < 4U; ++i) {
        value |= static_cast<std::uint32_t>(bytes[offset + i]) << (i * 8U);
    }
    return value;
}

std::uint32_t crc32(const std::uint8_t* bytes, std::size_t length) {
    std::uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t i = 0U; i < length; ++i) {
        crc ^= bytes[i];
        for (unsigned int bit = 0U; bit < 8U; ++bit) {
            const std::uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

bool encode_float(double value, std::uint32_t& encoded) {
    if (!std::isfinite(value) ||
        std::abs(value) > static_cast<double>(std::numeric_limits<float>::max())) {
        return false;
    }
    const float narrowed = static_cast<float>(value);
    if (!std::isfinite(narrowed)) return false;
    encoded = std::bit_cast<std::uint32_t>(narrowed);
    return true;
}

} // namespace

bool TelemetryFrameCodec::encode(
    const TelemetryFramePacket& packet,
    std::array<std::uint8_t, telemetry_frame_wire_size>& output) const {
    output.fill(0U);
    if (!packet.simulation_only || !std::isfinite(packet.timestamp_s) ||
        packet.timestamp_s < 0.0 ||
        packet.timestamp_s > static_cast<double>(
            std::numeric_limits<std::uint32_t>::max()) / 1000.0) {
        return false;
    }
    std::uint32_t temperature_bits = 0U;
    std::uint32_t voltage_bits = 0U;
    std::uint32_t snr_bits = 0U;
    if (!encode_float(packet.temperature_c, temperature_bits) ||
        !encode_float(packet.bus_voltage_v, voltage_bits) ||
        !encode_float(packet.snr_db, snr_bits)) {
        return false;
    }
    const auto timestamp_ms = static_cast<std::uint32_t>(
        std::llround(packet.timestamp_s * 1000.0));
    output[0] = magic_first;
    output[1] = magic_second;
    output[2] = format_version;
    output[3] = simulation_flag;
    write_u32_le(output, 4U, packet.sequence);
    write_u32_le(output, 8U, timestamp_ms);
    write_u32_le(output, 12U, temperature_bits);
    write_u32_le(output, 16U, voltage_bits);
    write_u32_le(output, 20U, snr_bits);
    write_u32_le(output, checksum_offset, crc32(output.data(), checksum_offset));
    return true;
}

bool TelemetryFrameCodec::decode(const std::uint8_t* input, std::size_t input_size,
                                 TelemetryFramePacket& packet) const {
    packet = TelemetryFramePacket{};
    if (input == nullptr || input_size != telemetry_frame_wire_size ||
        input[0] != magic_first || input[1] != magic_second ||
        input[2] != format_version || input[3] != simulation_flag ||
        read_u32_le(input, checksum_offset) != crc32(input, checksum_offset)) {
        return false;
    }
    const float temperature = std::bit_cast<float>(read_u32_le(input, 12U));
    const float voltage = std::bit_cast<float>(read_u32_le(input, 16U));
    const float snr = std::bit_cast<float>(read_u32_le(input, 20U));
    if (!std::isfinite(temperature) || !std::isfinite(voltage) || !std::isfinite(snr)) {
        return false;
    }
    packet.sequence = read_u32_le(input, 4U);
    packet.timestamp_s = static_cast<double>(read_u32_le(input, 8U)) / 1000.0;
    packet.temperature_c = static_cast<double>(temperature);
    packet.bus_voltage_v = static_cast<double>(voltage);
    packet.snr_db = static_cast<double>(snr);
    packet.simulation_only = true;
    return true;
}

} // namespace Platform
