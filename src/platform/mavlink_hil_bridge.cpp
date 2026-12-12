#include "platform/mavlink_hil_bridge.hpp"
#include "bsp/uart_driver.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace Platform {
namespace {

constexpr std::uint16_t mavlink_crc_init = 0xFFFFU;
constexpr double two_pi = 6.28318530717958647692;

void crc_accumulate(std::uint8_t data, std::uint16_t& crc) {
    std::uint8_t tmp = static_cast<std::uint8_t>(data ^ static_cast<std::uint8_t>(crc & 0xFFU));
    tmp = static_cast<std::uint8_t>(tmp ^ static_cast<std::uint8_t>(tmp << 4U));
    crc = static_cast<std::uint16_t>((crc >> 8U) ^
          (static_cast<std::uint16_t>(tmp) << 8U) ^
          (static_cast<std::uint16_t>(tmp) << 3U) ^
          (static_cast<std::uint16_t>(tmp) >> 4U));
}

template <typename T>
void write_le(std::uint8_t* dst, std::size_t offset, T value) {
    const auto raw = [&]() {
        if constexpr (std::is_same_v<T, float>) {
            return std::bit_cast<std::uint32_t>(value);
        } else if constexpr (std::is_same_v<T, std::int16_t>) {
            return static_cast<std::uint16_t>(value);
        } else if constexpr (std::is_same_v<T, std::int32_t>) {
            return static_cast<std::uint32_t>(value);
        } else {
            return value;
        }
    }();
    for (std::size_t i = 0U; i < sizeof(T); ++i) {
        dst[offset + i] = static_cast<std::uint8_t>((raw >> (i * 8U)) & 0xFFU);
    }
}

template <typename T>
T read_le(const std::uint8_t* src, std::size_t offset) {
    if constexpr (std::is_same_v<T, std::uint8_t>) {
        return src[offset];
    } else if constexpr (std::is_same_v<T, std::uint16_t>) {
        return static_cast<std::uint16_t>(
            static_cast<std::uint16_t>(src[offset]) |
            (static_cast<std::uint16_t>(src[offset + 1U]) << 8U));
    } else if constexpr (std::is_same_v<T, std::int16_t>) {
        return static_cast<std::int16_t>(read_le<std::uint16_t>(src, offset));
    } else if constexpr (std::is_same_v<T, std::uint32_t>) {
        std::uint32_t val = 0U;
        for (std::size_t i = 0U; i < 4U; ++i) {
            val |= static_cast<std::uint32_t>(src[offset + i]) << (i * 8U);
        }
        return val;
    } else if constexpr (std::is_same_v<T, std::int32_t>) {
        return static_cast<std::int32_t>(read_le<std::uint32_t>(src, offset));
    } else if constexpr (std::is_same_v<T, std::uint64_t>) {
        std::uint64_t val = 0ULL;
        for (std::size_t i = 0U; i < 8U; ++i) {
            val |= static_cast<std::uint64_t>(src[offset + i]) << (i * 8U);
        }
        return val;
    } else if constexpr (std::is_same_v<T, float>) {
        return std::bit_cast<float>(read_le<std::uint32_t>(src, offset));
    }
}

bool finalize_mavlink_v2_packet(std::uint32_t msgid,
                                std::uint8_t crc_extra,
                                std::uint8_t sysid,
                                std::uint8_t compid,
                                std::uint8_t seq,
                                const std::uint8_t* payload,
                                std::size_t payload_len,
                                std::array<std::uint8_t, mavlink_v2_max_frame_len>& out_bytes,
                                std::size_t& out_len) {
    if (payload == nullptr || payload_len == 0U || payload_len > mavlink_v2_max_payload_len) {
        return false;
    }
    // Standard MAVLink v2 zero-trimming: strip trailing zero bytes while keeping >= 1 byte.
    std::size_t trimmed_len = payload_len;
    while (trimmed_len > 1U && payload[trimmed_len - 1U] == 0U) {
        --trimmed_len;
    }

    out_bytes[0] = mavlink_v2_stx;
    out_bytes[1] = static_cast<std::uint8_t>(trimmed_len);
    out_bytes[2] = 0U;
    out_bytes[3] = 0U;
    out_bytes[4] = seq;
    out_bytes[5] = sysid;
    out_bytes[6] = compid;
    out_bytes[7] = static_cast<std::uint8_t>(msgid & 0xFFU);
    out_bytes[8] = static_cast<std::uint8_t>((msgid >> 8U) & 0xFFU);
    out_bytes[9] = static_cast<std::uint8_t>((msgid >> 16U) & 0xFFU);
    for (std::size_t i = 0U; i < trimmed_len; ++i) {
        out_bytes[mavlink_v2_header_len + i] = payload[i];
    }

    std::uint16_t crc = mavlink_crc_init;
    for (std::size_t i = 1U; i < mavlink_v2_header_len + trimmed_len; ++i) {
        crc_accumulate(out_bytes[i], crc);
    }
    crc_accumulate(crc_extra, crc);

    out_bytes[mavlink_v2_header_len + trimmed_len] = static_cast<std::uint8_t>(crc & 0xFFU);
    out_bytes[mavlink_v2_header_len + trimmed_len + 1U] = static_cast<std::uint8_t>((crc >> 8U) & 0xFFU);
    out_len = mavlink_v2_header_len + trimmed_len + mavlink_v2_checksum_len;
    return true;
}

std::uint64_t splitmix64(std::uint64_t& x) {
    x += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = x;
    z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31U);
}

std::uint64_t rotl64(std::uint64_t x, unsigned int k) {
    return (x << k) | (x >> (64U - k));
}

bool finite(double v) {
    return std::isfinite(v);
}

#ifdef _WIN32
bool ensure_winsock_initialized() {
    static const bool ok = []() -> bool {
        WSADATA wsa{};
        return WSAStartup(MAKEWORD(2, 2), &wsa) == 0;
    }();
    return ok;
}
#endif

} // namespace

bool MavlinkV2Codec::crc_extra_for_msgid(std::uint32_t msgid, std::uint8_t& crc_extra) {
    switch (msgid) {
        case mavlink_msg_id_hil_actuator_controls:
            crc_extra = mavlink_crc_extra_hil_actuator_controls;
            return true;
        case mavlink_msg_id_hil_sensor:
            crc_extra = mavlink_crc_extra_hil_sensor;
            return true;
        case mavlink_msg_id_hil_gps:
            crc_extra = mavlink_crc_extra_hil_gps;
            return true;
        default:
            return false;
    }
}

bool MavlinkV2Codec::encode_hil_sensor(const HilSensorMessage& msg,
                                       std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq,
                                       std::array<std::uint8_t, mavlink_v2_max_frame_len>& out_bytes,
                                       std::size_t& out_len) {
    std::array<std::uint8_t, hil_sensor_wire_len> payload{};
    write_le(payload.data(), 0U, msg.time_usec);
    write_le(payload.data(), 8U, msg.xacc);
    write_le(payload.data(), 12U, msg.yacc);
    write_le(payload.data(), 16U, msg.zacc);
    write_le(payload.data(), 20U, msg.xgyro);
    write_le(payload.data(), 24U, msg.ygyro);
    write_le(payload.data(), 28U, msg.zgyro);
    write_le(payload.data(), 32U, msg.xmag);
    write_le(payload.data(), 36U, msg.ymag);
    write_le(payload.data(), 40U, msg.zmag);
    write_le(payload.data(), 44U, msg.abs_pressure);
    write_le(payload.data(), 48U, msg.diff_pressure);
    write_le(payload.data(), 52U, msg.pressure_alt);
    write_le(payload.data(), 56U, msg.temperature);
    write_le(payload.data(), 60U, msg.fields_updated);
    payload[64] = msg.id;
    return finalize_mavlink_v2_packet(mavlink_msg_id_hil_sensor,
                                      mavlink_crc_extra_hil_sensor,
                                      sysid, compid, seq,
                                      payload.data(), payload.size(),
                                      out_bytes, out_len);
}

bool MavlinkV2Codec::encode_hil_gps(const HilGpsMessage& msg,
                                    std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq,
                                    std::array<std::uint8_t, mavlink_v2_max_frame_len>& out_bytes,
                                    std::size_t& out_len) {
    std::array<std::uint8_t, hil_gps_wire_len> payload{};
    write_le(payload.data(), 0U, msg.time_usec);
    write_le(payload.data(), 8U, msg.lat);
    write_le(payload.data(), 12U, msg.lon);
    write_le(payload.data(), 16U, msg.alt);
    write_le(payload.data(), 20U, msg.eph);
    write_le(payload.data(), 22U, msg.epv);
    write_le(payload.data(), 24U, msg.vel);
    write_le(payload.data(), 26U, msg.vn);
    write_le(payload.data(), 28U, msg.ve);
    write_le(payload.data(), 30U, msg.vd);
    write_le(payload.data(), 32U, msg.cog);
    payload[34] = msg.fix_type;
    payload[35] = msg.satellites_visible;
    return finalize_mavlink_v2_packet(mavlink_msg_id_hil_gps,
                                      mavlink_crc_extra_hil_gps,
                                      sysid, compid, seq,
                                      payload.data(), payload.size(),
                                      out_bytes, out_len);
}

bool MavlinkV2Codec::encode_hil_actuator_controls(
    const HilActuatorControlsMessage& msg,
    std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq,
    std::array<std::uint8_t, mavlink_v2_max_frame_len>& out_bytes,
    std::size_t& out_len) {
    std::array<std::uint8_t, hil_actuator_controls_wire_len> payload{};
    write_le(payload.data(), 0U, msg.time_usec);
    write_le(payload.data(), 8U, msg.flags);
    for (std::size_t i = 0U; i < 16U; ++i) {
        write_le(payload.data(), 16U + i * 4U, msg.controls[i]);
    }
    payload[80] = msg.mode;
    return finalize_mavlink_v2_packet(mavlink_msg_id_hil_actuator_controls,
                                      mavlink_crc_extra_hil_actuator_controls,
                                      sysid, compid, seq,
                                      payload.data(), payload.size(),
                                      out_bytes, out_len);
}

bool MavlinkV2Codec::decode_hil_sensor(const MavlinkV2Frame& frame, HilSensorMessage& msg) {
    if (frame.msgid != mavlink_msg_id_hil_sensor || frame.payload_len > hil_sensor_wire_len) {
        return false;
    }
    std::array<std::uint8_t, hil_sensor_wire_len> padded{};
    for (std::size_t i = 0U; i < frame.payload_len; ++i) padded[i] = frame.payload[i];

    msg.time_usec = read_le<std::uint64_t>(padded.data(), 0U);
    msg.xacc = read_le<float>(padded.data(), 8U);
    msg.yacc = read_le<float>(padded.data(), 12U);
    msg.zacc = read_le<float>(padded.data(), 16U);
    msg.xgyro = read_le<float>(padded.data(), 20U);
    msg.ygyro = read_le<float>(padded.data(), 24U);
    msg.zgyro = read_le<float>(padded.data(), 28U);
    msg.xmag = read_le<float>(padded.data(), 32U);
    msg.ymag = read_le<float>(padded.data(), 36U);
    msg.zmag = read_le<float>(padded.data(), 40U);
    msg.abs_pressure = read_le<float>(padded.data(), 44U);
    msg.diff_pressure = read_le<float>(padded.data(), 48U);
    msg.pressure_alt = read_le<float>(padded.data(), 52U);
    msg.temperature = read_le<float>(padded.data(), 56U);
    msg.fields_updated = read_le<std::uint32_t>(padded.data(), 60U);
    msg.id = padded[64];
    return std::isfinite(msg.xacc) && std::isfinite(msg.yacc) && std::isfinite(msg.zacc) &&
           std::isfinite(msg.xgyro) && std::isfinite(msg.ygyro) && std::isfinite(msg.zgyro);
}

bool MavlinkV2Codec::decode_hil_gps(const MavlinkV2Frame& frame, HilGpsMessage& msg) {
    if (frame.msgid != mavlink_msg_id_hil_gps || frame.payload_len > hil_gps_wire_len) {
        return false;
    }
    std::array<std::uint8_t, hil_gps_wire_len> padded{};
    for (std::size_t i = 0U; i < frame.payload_len; ++i) padded[i] = frame.payload[i];

    msg.time_usec = read_le<std::uint64_t>(padded.data(), 0U);
    msg.lat = read_le<std::int32_t>(padded.data(), 8U);
    msg.lon = read_le<std::int32_t>(padded.data(), 12U);
    msg.alt = read_le<std::int32_t>(padded.data(), 16U);
    msg.eph = read_le<std::uint16_t>(padded.data(), 20U);
    msg.epv = read_le<std::uint16_t>(padded.data(), 22U);
    msg.vel = read_le<std::uint16_t>(padded.data(), 24U);
    msg.vn = read_le<std::int16_t>(padded.data(), 26U);
    msg.ve = read_le<std::int16_t>(padded.data(), 28U);
    msg.vd = read_le<std::int16_t>(padded.data(), 30U);
    msg.cog = read_le<std::uint16_t>(padded.data(), 32U);
    msg.fix_type = padded[34];
    msg.satellites_visible = padded[35];
    return true;
}

bool MavlinkV2Codec::decode_hil_actuator_controls(const MavlinkV2Frame& frame,
                                                  HilActuatorControlsMessage& msg) {
    if (frame.msgid != mavlink_msg_id_hil_actuator_controls ||
        frame.payload_len > hil_actuator_controls_wire_len) {
        return false;
    }
    std::array<std::uint8_t, hil_actuator_controls_wire_len> padded{};
    for (std::size_t i = 0U; i < frame.payload_len; ++i) padded[i] = frame.payload[i];

    msg.time_usec = read_le<std::uint64_t>(padded.data(), 0U);
    msg.flags = read_le<std::uint64_t>(padded.data(), 8U);
    for (std::size_t i = 0U; i < 16U; ++i) {
        msg.controls[i] = read_le<float>(padded.data(), 16U + i * 4U);
        if (!std::isfinite(msg.controls[i])) return false;
    }
    msg.mode = padded[80];
    return true;
}

void MavlinkV2Parser::reset() {
    state_ = State::WaitStx;
    current_ = MavlinkV2Frame{};
    payload_index_ = 0U;
    signature_remaining_ = 0U;
    running_crc_ = mavlink_crc_init;
    expected_seq_ = 0U;
    has_seq_ = false;
    stats_ = MavlinkParserStats{};
}

bool MavlinkV2Parser::feed_byte(std::uint8_t byte, MavlinkV2Frame& out_frame) {
    switch (state_) {
        case State::WaitStx:
            if (byte == mavlink_v2_stx) {
                current_ = MavlinkV2Frame{};
                running_crc_ = mavlink_crc_init;
                payload_index_ = 0U;
                state_ = State::ReadLen;
            }
            return false;

        case State::ReadLen:
            current_.payload_len = byte;
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadIncompatFlags;
            return false;

        case State::ReadIncompatFlags:
            current_.incompat_flags = byte;
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadCompatFlags;
            return false;

        case State::ReadCompatFlags:
            current_.compat_flags = byte;
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadSeq;
            return false;

        case State::ReadSeq:
            current_.seq = byte;
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadSysId;
            return false;

        case State::ReadSysId:
            current_.sysid = byte;
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadCompId;
            return false;

        case State::ReadCompId:
            current_.compid = byte;
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadMsgId0;
            return false;

        case State::ReadMsgId0:
            current_.msgid = static_cast<std::uint32_t>(byte);
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadMsgId1;
            return false;

        case State::ReadMsgId1:
            current_.msgid |= static_cast<std::uint32_t>(byte) << 8U;
            crc_accumulate(byte, running_crc_);
            state_ = State::ReadMsgId2;
            return false;

        case State::ReadMsgId2:
            current_.msgid |= static_cast<std::uint32_t>(byte) << 16U;
            crc_accumulate(byte, running_crc_);
            if (current_.payload_len == 0U) {
                state_ = State::ReadCrcLo;
            } else {
                state_ = State::ReadPayload;
            }
            return false;

        case State::ReadPayload:
            current_.payload[payload_index_++] = byte;
            crc_accumulate(byte, running_crc_);
            if (payload_index_ >= current_.payload_len) {
                state_ = State::ReadCrcLo;
            }
            return false;

        case State::ReadCrcLo:
            current_.checksum = static_cast<std::uint16_t>(byte);
            state_ = State::ReadCrcHi;
            return false;

        case State::ReadCrcHi: {
            current_.checksum |= static_cast<std::uint16_t>(byte) << 8U;
            std::uint8_t crc_extra = 0U;
            if (!MavlinkV2Codec::crc_extra_for_msgid(current_.msgid, crc_extra)) {
                ++stats_.unknown_msg_drops;
                state_ = State::WaitStx;
                return false;
            }
            crc_accumulate(crc_extra, running_crc_);
            if (running_crc_ != current_.checksum) {
                ++stats_.crc_errors;
                state_ = State::WaitStx;
                return false;
            }
            if ((current_.incompat_flags & 0x01U) != 0U) {
                signature_remaining_ = 13U;
                state_ = State::SkipSignature;
                return false;
            }
            if (has_seq_ && current_.seq != expected_seq_) {
                ++stats_.sequence_gaps;
            }
            expected_seq_ = static_cast<std::uint8_t>(current_.seq + 1U);
            has_seq_ = true;
            ++stats_.frames_decoded;
            out_frame = current_;
            state_ = State::WaitStx;
            return true;
        }

        case State::SkipSignature:
            --signature_remaining_;
            if (signature_remaining_ == 0U) {
                if (has_seq_ && current_.seq != expected_seq_) {
                    ++stats_.sequence_gaps;
                }
                expected_seq_ = static_cast<std::uint8_t>(current_.seq + 1U);
                has_seq_ = true;
                ++stats_.frames_decoded;
                out_frame = current_;
                state_ = State::WaitStx;
                return true;
            }
            return false;
    }
    state_ = State::WaitStx;
    return false;
}

UdpHilTransport::~UdpHilTransport() {
    close();
}

bool UdpHilTransport::open(const char* local_bind_ip, std::uint16_t local_port,
                           const char* remote_ip, std::uint16_t remote_port) {
    close();
#ifdef _WIN32
    if (!ensure_winsock_initialized()) return false;
    const SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) return false;
    u_long non_blocking = 1UL;
    if (ioctlsocket(s, FIONBIO, &non_blocking) != 0) {
        closesocket(s);
        return false;
    }
#else
    const int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return false;
    const int flags = fcntl(s, F_GETFL, 0);
    if (flags < 0 || fcntl(s, F_SETFL, flags | O_NONBLOCK) < 0) {
        ::close(s);
        return false;
    }
#endif

    sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_port = htons(local_port);
    if (local_bind_ip != nullptr && local_bind_ip[0] != '\0') {
        if (inet_pton(AF_INET, local_bind_ip, &local_addr.sin_addr) != 1) {
#ifdef _WIN32
            closesocket(s);
#else
            ::close(s);
#endif
            return false;
        }
    } else {
        local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    }

    if (bind(s, reinterpret_cast<const sockaddr*>(&local_addr), sizeof(local_addr)) != 0) {
#ifdef _WIN32
        closesocket(s);
#else
        ::close(s);
#endif
        return false;
    }

    remote_addr_be_ = 0U;
    remote_port_be_ = 0U;
    if (remote_ip != nullptr && remote_ip[0] != '\0' && remote_port != 0U) {
        in_addr addr{};
        if (inet_pton(AF_INET, remote_ip, &addr) != 1) {
#ifdef _WIN32
            closesocket(s);
#else
            ::close(s);
#endif
            return false;
        }
        remote_addr_be_ = addr.s_addr;
        remote_port_be_ = htons(remote_port);
    }

    socket_handle_ = static_cast<std::uintptr_t>(s);
    open_ = true;
    return true;
}

void UdpHilTransport::close() {
    if (!open_) return;
#ifdef _WIN32
    closesocket(static_cast<SOCKET>(socket_handle_));
#else
    ::close(static_cast<int>(socket_handle_));
#endif
    socket_handle_ = static_cast<std::uintptr_t>(-1);
    remote_addr_be_ = 0U;
    remote_port_be_ = 0U;
    open_ = false;
}

bool UdpHilTransport::send_bytes(const std::uint8_t* data, std::size_t length) {
    if (!open_ || data == nullptr || length == 0U || remote_port_be_ == 0U) return false;
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = remote_port_be_;
    dst.sin_addr.s_addr = remote_addr_be_;
#ifdef _WIN32
    const int sent = sendto(static_cast<SOCKET>(socket_handle_),
                            reinterpret_cast<const char*>(data),
                            static_cast<int>(length), 0,
                            reinterpret_cast<const sockaddr*>(&dst),
                            static_cast<int>(sizeof(dst)));
    return sent == static_cast<int>(length);
#else
    const ssize_t sent = sendto(static_cast<int>(socket_handle_),
                                data, length, 0,
                                reinterpret_cast<const sockaddr*>(&dst),
                                sizeof(dst));
    return sent == static_cast<ssize_t>(length);
#endif
}

std::size_t UdpHilTransport::receive_bytes(std::uint8_t* out, std::size_t max_length) {
    if (!open_ || out == nullptr || max_length == 0U) return 0U;
    sockaddr_in src{};
#ifdef _WIN32
    int addr_len = static_cast<int>(sizeof(src));
    const int n = recvfrom(static_cast<SOCKET>(socket_handle_),
                           reinterpret_cast<char*>(out),
                           static_cast<int>(max_length), 0,
                           reinterpret_cast<sockaddr*>(&src), &addr_len);
    return n > 0 ? static_cast<std::size_t>(n) : 0U;
#else
    socklen_t addr_len = sizeof(src);
    const ssize_t n = recvfrom(static_cast<int>(socket_handle_),
                               out, max_length, 0,
                               reinterpret_cast<sockaddr*>(&src), &addr_len);
    return n > 0 ? static_cast<std::size_t>(n) : 0U;
#endif
}

bool UartHilTransport::init(std::uint32_t baud_rate, bool loopback) {
    UARTDriver::init(baud_rate);
    UARTDriver::set_loopback(loopback);
    return true;
}

bool UartHilTransport::send_bytes(const std::uint8_t* data, std::size_t length) {
    if (data == nullptr || length == 0U) return false;
    return UARTDriver::write_bytes(data, length) == length;
}

std::size_t UartHilTransport::receive_bytes(std::uint8_t* out, std::size_t max_length) {
    return UARTDriver::read_bytes(out, max_length);
}

void LoopbackHilTransport::reset() {
    head_ = 0U;
    tail_ = 0U;
    count_ = 0U;
}

bool LoopbackHilTransport::send_bytes(const std::uint8_t* data, std::size_t length) {
    if (data == nullptr || length == 0U || count_ + length > buffer_capacity) return false;
    for (std::size_t i = 0U; i < length; ++i) {
        buffer_[head_] = data[i];
        head_ = (head_ + 1U) % buffer_capacity;
        ++count_;
    }
    return true;
}

std::size_t LoopbackHilTransport::receive_bytes(std::uint8_t* out, std::size_t max_length) {
    if (out == nullptr || max_length == 0U) return 0U;
    const std::size_t n = std::min(max_length, count_);
    for (std::size_t i = 0U; i < n; ++i) {
        out[i] = buffer_[tail_];
        tail_ = (tail_ + 1U) % buffer_capacity;
        --count_;
    }
    return n;
}

bool MavlinkHilBridge::attach(IHilTransport* transport, std::uint8_t system_id,
                              std::uint8_t component_id) {
    if (transport == nullptr) return false;
    transport_ = transport;
    sysid_ = system_id;
    compid_ = component_id;
    reset();
    return true;
}

void MavlinkHilBridge::reset() {
    tx_seq_ = 0U;
    tx_packets_ = 0ULL;
    parser_.reset();
    latest_actuator_ = HilActuatorControlsMessage{};
    latest_sensor_ = HilSensorMessage{};
    latest_gps_ = HilGpsMessage{};
    has_actuator_ = false;
    has_sensor_ = false;
    has_gps_ = false;
}

bool MavlinkHilBridge::send_hil_sensor(const HilSensorMessage& msg) {
    if (transport_ == nullptr) return false;
    std::array<std::uint8_t, mavlink_v2_max_frame_len> packet{};
    std::size_t packet_len = 0U;
    if (!MavlinkV2Codec::encode_hil_sensor(msg, sysid_, compid_, tx_seq_, packet, packet_len)) {
        return false;
    }
    if (!transport_->send_bytes(packet.data(), packet_len)) return false;
    ++tx_seq_;
    ++tx_packets_;
    return true;
}

bool MavlinkHilBridge::send_hil_gps(const HilGpsMessage& msg) {
    if (transport_ == nullptr) return false;
    std::array<std::uint8_t, mavlink_v2_max_frame_len> packet{};
    std::size_t packet_len = 0U;
    if (!MavlinkV2Codec::encode_hil_gps(msg, sysid_, compid_, tx_seq_, packet, packet_len)) {
        return false;
    }
    if (!transport_->send_bytes(packet.data(), packet_len)) return false;
    ++tx_seq_;
    ++tx_packets_;
    return true;
}

bool MavlinkHilBridge::send_hil_actuator_controls(const HilActuatorControlsMessage& msg) {
    if (transport_ == nullptr) return false;
    std::array<std::uint8_t, mavlink_v2_max_frame_len> packet{};
    std::size_t packet_len = 0U;
    if (!MavlinkV2Codec::encode_hil_actuator_controls(msg, sysid_, compid_, tx_seq_,
                                                      packet, packet_len)) {
        return false;
    }
    if (!transport_->send_bytes(packet.data(), packet_len)) return false;
    ++tx_seq_;
    ++tx_packets_;
    return true;
}

std::size_t MavlinkHilBridge::poll(std::size_t max_bytes) {
    if (transport_ == nullptr || max_bytes == 0U) return 0U;
    std::array<std::uint8_t, 512U> chunk{};
    std::size_t remaining = max_bytes;
    std::size_t decoded_count = 0U;
    MavlinkV2Frame frame{};

    while (remaining > 0U) {
        const std::size_t to_read = std::min(remaining, chunk.size());
        const std::size_t n = transport_->receive_bytes(chunk.data(), to_read);
        if (n == 0U) break;
        remaining -= n;
        for (std::size_t i = 0U; i < n; ++i) {
            if (!parser_.feed_byte(chunk[i], frame)) continue;
            if (frame.msgid == mavlink_msg_id_hil_actuator_controls) {
                HilActuatorControlsMessage decoded{};
                if (MavlinkV2Codec::decode_hil_actuator_controls(frame, decoded)) {
                    latest_actuator_ = decoded;
                    has_actuator_ = true;
                    ++decoded_count;
                }
            } else if (frame.msgid == mavlink_msg_id_hil_sensor) {
                HilSensorMessage decoded{};
                if (MavlinkV2Codec::decode_hil_sensor(frame, decoded)) {
                    latest_sensor_ = decoded;
                    has_sensor_ = true;
                    ++decoded_count;
                }
            } else if (frame.msgid == mavlink_msg_id_hil_gps) {
                HilGpsMessage decoded{};
                if (MavlinkV2Codec::decode_hil_gps(frame, decoded)) {
                    latest_gps_ = decoded;
                    has_gps_ = true;
                    ++decoded_count;
                }
            }
        }
    }
    return decoded_count;
}

bool AllanVarianceImuNoiseModel::configure(const ImuAllanVarianceConfig& config) {
    if (!finite(config.gyro_noise_density_rad_s_sqrt_hz) || config.gyro_noise_density_rad_s_sqrt_hz < 0.0 ||
        !finite(config.gyro_bias_instability_rad_s) || config.gyro_bias_instability_rad_s < 0.0 ||
        !finite(config.gyro_random_walk_rad_s2_sqrt_hz) || config.gyro_random_walk_rad_s2_sqrt_hz < 0.0 ||
        !finite(config.gyro_correlation_time_s) || config.gyro_correlation_time_s <= 0.0 ||
        !finite(config.accel_noise_density_m_s2_sqrt_hz) || config.accel_noise_density_m_s2_sqrt_hz < 0.0 ||
        !finite(config.accel_bias_instability_m_s2) || config.accel_bias_instability_m_s2 < 0.0 ||
        !finite(config.accel_random_walk_m_s3_sqrt_hz) || config.accel_random_walk_m_s3_sqrt_hz < 0.0 ||
        !finite(config.accel_correlation_time_s) || config.accel_correlation_time_s <= 0.0 ||
        !finite(config.vibration_accel_gain_m_s2) || config.vibration_accel_gain_m_s2 < 0.0 ||
        !finite(config.vibration_gyro_gain_rad_s) || config.vibration_gyro_gain_rad_s < 0.0 ||
        !finite(config.rotor_blade_pass_hz) || config.rotor_blade_pass_hz < 0.0) {
        configured_ = false;
        return false;
    }
    config_ = config;
    configured_ = true;
    reset();
    return true;
}

void AllanVarianceImuNoiseModel::reset() {
    std::uint64_t seed = config_.seed == 0ULL ? 0xA3E0C0DE2026ULL : config_.seed;
    for (std::size_t i = 0U; i < 4U; ++i) {
        rng_state_[i] = splitmix64(seed);
    }
    gyro_bias_ = {};
    accel_bias_ = {};
    gyro_rrw_ = {};
    accel_rrw_ = {};
    phase_rad_ = 0.0;
    has_spare_normal_ = false;
    spare_normal_ = 0.0;
}

double AllanVarianceImuNoiseModel::next_uniform_open() {
    // xoshiro256** generator returning (0, 1].
    const std::uint64_t result = rotl64(rng_state_[1] * 5ULL, 7U) * 9ULL;
    const std::uint64_t t = rng_state_[1] << 17U;
    rng_state_[2] ^= rng_state_[0];
    rng_state_[3] ^= rng_state_[1];
    rng_state_[1] ^= rng_state_[2];
    rng_state_[0] ^= rng_state_[3];
    rng_state_[2] ^= t;
    rng_state_[3] = rotl64(rng_state_[3], 45U);

    constexpr double inv53 = 1.0 / 9007199254740992.0; // 2^-53
    const double u = static_cast<double>(result >> 11U) * inv53;
    return std::clamp(u, 1e-12, 1.0 - 1e-12);
}

double AllanVarianceImuNoiseModel::next_normal() {
    if (has_spare_normal_) {
        has_spare_normal_ = false;
        return spare_normal_;
    }
    const double u1 = next_uniform_open();
    const double u2 = next_uniform_open();
    const double r = std::sqrt(-2.0 * std::log(u1));
    const double theta = two_pi * u2;
    spare_normal_ = r * std::sin(theta);
    has_spare_normal_ = true;
    return r * std::cos(theta);
}

bool AllanVarianceImuNoiseModel::sample(const CoreAI::Vector3D& true_accel_body_m_s2,
                                        const CoreAI::Vector3D& true_gyro_body_rad_s,
                                        double dt_s,
                                        double throttle_fraction,
                                        CoreAI::Vector3D& noisy_accel_out,
                                        CoreAI::Vector3D& noisy_gyro_out) {
    if (!configured_ || !finite(dt_s) || dt_s <= 0.0 || dt_s > 0.1 ||
        !finite(throttle_fraction) || throttle_fraction < 0.0 || throttle_fraction > 1.0 ||
        !finite(true_accel_body_m_s2.x) || !finite(true_accel_body_m_s2.y) || !finite(true_accel_body_m_s2.z) ||
        !finite(true_gyro_body_rad_s.x) || !finite(true_gyro_body_rad_s.y) || !finite(true_gyro_body_rad_s.z)) {
        return false;
    }

    const double inv_sqrt_dt = 1.0 / std::sqrt(dt_s);
    const double sqrt_dt = std::sqrt(dt_s);

    const double gyro_white_sigma = config_.gyro_noise_density_rad_s_sqrt_hz * inv_sqrt_dt;
    const double accel_white_sigma = config_.accel_noise_density_m_s2_sqrt_hz * inv_sqrt_dt;

    const double phi_g = std::exp(-dt_s / config_.gyro_correlation_time_s);
    const double sigma_bi_g = config_.gyro_bias_instability_rad_s *
                              std::sqrt(std::max(0.0, 1.0 - phi_g * phi_g));
    const double phi_a = std::exp(-dt_s / config_.accel_correlation_time_s);
    const double sigma_bi_a = config_.accel_bias_instability_m_s2 *
                              std::sqrt(std::max(0.0, 1.0 - phi_a * phi_a));

    const double sigma_rrw_g = config_.gyro_random_walk_rad_s2_sqrt_hz * sqrt_dt;
    const double sigma_rrw_a = config_.accel_random_walk_m_s3_sqrt_hz * sqrt_dt;

    auto update_axis = [&](double& bi, double& rrw, double phi, double s_bi, double s_rrw) {
        bi = phi * bi + s_bi * next_normal();
        rrw += s_rrw * next_normal();
        return bi + rrw;
    };

    const double bgx = update_axis(gyro_bias_.x, gyro_rrw_.x, phi_g, sigma_bi_g, sigma_rrw_g);
    const double bgy = update_axis(gyro_bias_.y, gyro_rrw_.y, phi_g, sigma_bi_g, sigma_rrw_g);
    const double bgz = update_axis(gyro_bias_.z, gyro_rrw_.z, phi_g, sigma_bi_g, sigma_rrw_g);

    const double bax = update_axis(accel_bias_.x, accel_rrw_.x, phi_a, sigma_bi_a, sigma_rrw_a);
    const double bay = update_axis(accel_bias_.y, accel_rrw_.y, phi_a, sigma_bi_a, sigma_rrw_a);
    const double baz = update_axis(accel_bias_.z, accel_rrw_.z, phi_a, sigma_bi_a, sigma_rrw_a);

    // Rotor-harmonic + quadratic-thrust structural vibration term.
    phase_rad_ = std::fmod(phase_rad_ + two_pi * config_.rotor_blade_pass_hz * dt_s, two_pi);
    const double thrust_scale = throttle_fraction * throttle_fraction;
    const double vib_s1 = std::sin(phase_rad_);
    const double vib_c1 = std::cos(phase_rad_);
    const double vib_s2 = std::sin(2.0 * phase_rad_);

    noisy_accel_out = {
        true_accel_body_m_s2.x + bax + accel_white_sigma * next_normal() +
            thrust_scale * config_.vibration_accel_gain_m_s2 * vib_s1,
        true_accel_body_m_s2.y + bay + accel_white_sigma * next_normal() +
            thrust_scale * config_.vibration_accel_gain_m_s2 * vib_c1,
        true_accel_body_m_s2.z + baz + accel_white_sigma * next_normal() +
            thrust_scale * config_.vibration_accel_gain_m_s2 * 0.7 * vib_s2
    };
    noisy_gyro_out = {
        true_gyro_body_rad_s.x + bgx + gyro_white_sigma * next_normal() +
            thrust_scale * config_.vibration_gyro_gain_rad_s * vib_c1,
        true_gyro_body_rad_s.y + bgy + gyro_white_sigma * next_normal() +
            thrust_scale * config_.vibration_gyro_gain_rad_s * vib_s1,
        true_gyro_body_rad_s.z + bgz + gyro_white_sigma * next_normal() +
            thrust_scale * config_.vibration_gyro_gain_rad_s * 0.5 * vib_s2
    };
    return true;
}

bool EscActuatorLagFilter::configure(double time_constant_s,
                                     std::size_t channel_count,
                                     double min_output,
                                     double max_output) {
    if (!finite(time_constant_s) || time_constant_s < 0.0 ||
        channel_count == 0U || channel_count > max_channels ||
        !finite(min_output) || !finite(max_output) || min_output > max_output) {
        configured_ = false;
        return false;
    }
    tau_s_ = time_constant_s;
    channel_count_ = channel_count;
    min_output_ = min_output;
    max_output_ = max_output;
    configured_ = true;
    reset(std::clamp(0.0, min_output_, max_output_));
    return true;
}

void EscActuatorLagFilter::reset(double initial_value) {
    const double clamped = std::clamp(finite(initial_value) ? initial_value : 0.0,
                                      min_output_, max_output_);
    state_.fill(clamped);
}

bool EscActuatorLagFilter::step(const double* commands, std::size_t count,
                                double dt_s, double* outputs) {
    if (!configured_ || commands == nullptr || outputs == nullptr ||
        count == 0U || count > channel_count_ || !finite(dt_s) || dt_s <= 0.0) {
        return false;
    }
    const double alpha = (tau_s_ <= 1e-9) ? 1.0 : (1.0 - std::exp(-dt_s / tau_s_));
    for (std::size_t i = 0U; i < count; ++i) {
        if (!finite(commands[i])) return false;
        const double target = std::clamp(commands[i], min_output_, max_output_);
        state_[i] = std::clamp(state_[i] + alpha * (target - state_[i]), min_output_, max_output_);
        outputs[i] = state_[i];
    }
    return true;
}

bool EscActuatorLagFilter::step_f32(const float* commands, std::size_t count,
                                    double dt_s, float* outputs) {
    if (!configured_ || commands == nullptr || outputs == nullptr ||
        count == 0U || count > channel_count_ || !finite(dt_s) || dt_s <= 0.0) {
        return false;
    }
    const double alpha = (tau_s_ <= 1e-9) ? 1.0 : (1.0 - std::exp(-dt_s / tau_s_));
    for (std::size_t i = 0U; i < count; ++i) {
        if (!std::isfinite(commands[i])) return false;
        const double target = std::clamp(static_cast<double>(commands[i]), min_output_, max_output_);
        state_[i] = std::clamp(state_[i] + alpha * (target - state_[i]), min_output_, max_output_);
        outputs[i] = static_cast<float>(state_[i]);
    }
    return true;
}

double EscActuatorLagFilter::output(std::size_t channel) const {
    if (!configured_ || channel >= channel_count_) return 0.0;
    return state_[channel];
}

} // namespace Platform
