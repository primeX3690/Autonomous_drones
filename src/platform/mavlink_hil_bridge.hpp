#ifndef PLATFORM_MAVLINK_HIL_BRIDGE_HPP
#define PLATFORM_MAVLINK_HIL_BRIDGE_HPP

#include "core_ai/flight_dynamics/six_dof.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace Platform {

inline constexpr std::uint8_t mavlink_v2_stx = 0xFDU;
inline constexpr std::size_t mavlink_v2_header_len = 10U;
inline constexpr std::size_t mavlink_v2_checksum_len = 2U;
inline constexpr std::size_t mavlink_v2_max_payload_len = 255U;
inline constexpr std::size_t mavlink_v2_max_frame_len = 280U;

inline constexpr std::uint32_t mavlink_msg_id_hil_actuator_controls = 93U;
inline constexpr std::uint32_t mavlink_msg_id_hil_sensor = 107U;
inline constexpr std::uint32_t mavlink_msg_id_hil_gps = 113U;

inline constexpr std::uint8_t mavlink_crc_extra_hil_actuator_controls = 47U;
inline constexpr std::uint8_t mavlink_crc_extra_hil_sensor = 108U;
inline constexpr std::uint8_t mavlink_crc_extra_hil_gps = 124U;

inline constexpr std::size_t hil_actuator_controls_wire_len = 81U;
inline constexpr std::size_t hil_sensor_wire_len = 65U;
inline constexpr std::size_t hil_gps_wire_len = 36U;

struct HilSensorMessage {
    std::uint64_t time_usec{0ULL};
    float xacc{0.0F};
    float yacc{0.0F};
    float zacc{0.0F};
    float xgyro{0.0F};
    float ygyro{0.0F};
    float zgyro{0.0F};
    float xmag{0.0F};
    float ymag{0.0F};
    float zmag{0.0F};
    float abs_pressure{1013.25F};
    float diff_pressure{0.0F};
    float pressure_alt{0.0F};
    float temperature{25.0F};
    std::uint32_t fields_updated{0x1FFFU};
    std::uint8_t id{0U};
};

struct HilGpsMessage {
    std::uint64_t time_usec{0ULL};
    std::int32_t lat{0};
    std::int32_t lon{0};
    std::int32_t alt{0};
    std::uint16_t eph{100U};
    std::uint16_t epv{150U};
    std::uint16_t vel{0U};
    std::int16_t vn{0};
    std::int16_t ve{0};
    std::int16_t vd{0};
    std::uint16_t cog{0U};
    std::uint8_t fix_type{3U};
    std::uint8_t satellites_visible{12U};
};

struct HilActuatorControlsMessage {
    std::uint64_t time_usec{0ULL};
    std::uint64_t flags{0ULL};
    std::array<float, 16U> controls{};
    std::uint8_t mode{0U};
};

struct MavlinkV2Frame {
    std::uint8_t payload_len{0U};
    std::uint8_t incompat_flags{0U};
    std::uint8_t compat_flags{0U};
    std::uint8_t seq{0U};
    std::uint8_t sysid{1U};
    std::uint8_t compid{1U};
    std::uint32_t msgid{0U};
    std::array<std::uint8_t, mavlink_v2_max_payload_len> payload{};
    std::uint16_t checksum{0U};
};

struct MavlinkParserStats {
    std::uint64_t frames_decoded{0ULL};
    std::uint64_t crc_errors{0ULL};
    std::uint64_t unknown_msg_drops{0ULL};
    std::uint64_t sequence_gaps{0ULL};
};

class MavlinkV2Codec {
public:
    static bool crc_extra_for_msgid(std::uint32_t msgid, std::uint8_t& crc_extra);

    static bool encode_hil_sensor(const HilSensorMessage& msg,
                                  std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq,
                                  std::array<std::uint8_t, mavlink_v2_max_frame_len>& out_bytes,
                                  std::size_t& out_len);
    static bool encode_hil_gps(const HilGpsMessage& msg,
                               std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq,
                               std::array<std::uint8_t, mavlink_v2_max_frame_len>& out_bytes,
                               std::size_t& out_len);
    static bool encode_hil_actuator_controls(const HilActuatorControlsMessage& msg,
                                             std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq,
                                             std::array<std::uint8_t, mavlink_v2_max_frame_len>& out_bytes,
                                             std::size_t& out_len);

    static bool decode_hil_sensor(const MavlinkV2Frame& frame, HilSensorMessage& msg);
    static bool decode_hil_gps(const MavlinkV2Frame& frame, HilGpsMessage& msg);
    static bool decode_hil_actuator_controls(const MavlinkV2Frame& frame,
                                             HilActuatorControlsMessage& msg);
};

class MavlinkV2Parser {
public:
    void reset();
    bool feed_byte(std::uint8_t byte, MavlinkV2Frame& out_frame);
    const MavlinkParserStats& stats() const { return stats_; }

private:
    enum class State : std::uint8_t {
        WaitStx,
        ReadLen,
        ReadIncompatFlags,
        ReadCompatFlags,
        ReadSeq,
        ReadSysId,
        ReadCompId,
        ReadMsgId0,
        ReadMsgId1,
        ReadMsgId2,
        ReadPayload,
        ReadCrcLo,
        ReadCrcHi,
        SkipSignature
    };

    State state_{State::WaitStx};
    MavlinkV2Frame current_{};
    std::size_t payload_index_{0U};
    std::size_t signature_remaining_{0U};
    std::uint16_t running_crc_{0xFFFFU};
    std::uint8_t expected_seq_{0U};
    bool has_seq_{false};
    MavlinkParserStats stats_{};
};

class IHilTransport {
public:
    virtual ~IHilTransport() = default;
    virtual bool send_bytes(const std::uint8_t* data, std::size_t length) = 0;
    virtual std::size_t receive_bytes(std::uint8_t* out, std::size_t max_length) = 0;
};

// Non-blocking UDP socket transport for PX4 SITL / Gazebo lockstep communication.
class UdpHilTransport final : public IHilTransport {
public:
    UdpHilTransport() = default;
    ~UdpHilTransport() override;

    UdpHilTransport(const UdpHilTransport&) = delete;
    UdpHilTransport& operator=(const UdpHilTransport&) = delete;

    bool open(const char* local_bind_ip, std::uint16_t local_port,
              const char* remote_ip, std::uint16_t remote_port);
    void close();
    bool is_open() const { return open_; }

    bool send_bytes(const std::uint8_t* data, std::size_t length) override;
    std::size_t receive_bytes(std::uint8_t* out, std::size_t max_length) override;

private:
    std::uintptr_t socket_handle_{static_cast<std::uintptr_t>(-1)};
    std::uint32_t remote_addr_be_{0U};
    std::uint16_t remote_port_be_{0U};
    bool open_{false};
};

// UART ring-buffer transport connecting directly to BSP UARTDriver (Pixhawk / STM32).
class UartHilTransport final : public IHilTransport {
public:
    bool init(std::uint32_t baud_rate = 921600U, bool loopback = false);
    bool send_bytes(const std::uint8_t* data, std::size_t length) override;
    std::size_t receive_bytes(std::uint8_t* out, std::size_t max_length) override;
};

// Zero-allocation in-memory loopback transport for deterministic SIL testing.
class LoopbackHilTransport final : public IHilTransport {
public:
    static constexpr std::size_t buffer_capacity = 4096U;
    void reset();
    bool send_bytes(const std::uint8_t* data, std::size_t length) override;
    std::size_t receive_bytes(std::uint8_t* out, std::size_t max_length) override;
    std::size_t available() const { return count_; }

private:
    std::array<std::uint8_t, buffer_capacity> buffer_{};
    std::size_t head_{0U};
    std::size_t tail_{0U};
    std::size_t count_{0U};
};

class MavlinkHilBridge {
public:
    bool attach(IHilTransport* transport, std::uint8_t system_id = 1U, std::uint8_t component_id = 1U);
    void reset();

    bool send_hil_sensor(const HilSensorMessage& msg);
    bool send_hil_gps(const HilGpsMessage& msg);
    bool send_hil_actuator_controls(const HilActuatorControlsMessage& msg);

    std::size_t poll(std::size_t max_bytes = 1024U);

    bool has_actuator_controls() const { return has_actuator_; }
    const HilActuatorControlsMessage& latest_actuator_controls() const { return latest_actuator_; }
    bool has_sensor() const { return has_sensor_; }
    const HilSensorMessage& latest_sensor() const { return latest_sensor_; }
    bool has_gps() const { return has_gps_; }
    const HilGpsMessage& latest_gps() const { return latest_gps_; }
    const MavlinkParserStats& parser_stats() const { return parser_.stats(); }
    std::uint64_t tx_packets() const { return tx_packets_; }

private:
    IHilTransport* transport_{nullptr};
    std::uint8_t sysid_{1U};
    std::uint8_t compid_{1U};
    std::uint8_t tx_seq_{0U};
    std::uint64_t tx_packets_{0ULL};
    MavlinkV2Parser parser_{};
    HilActuatorControlsMessage latest_actuator_{};
    HilSensorMessage latest_sensor_{};
    HilGpsMessage latest_gps_{};
    bool has_actuator_{false};
    bool has_sensor_{false};
    bool has_gps_{false};
};

// Allan-Variance IMU vibration & stochastic noise model (ARW/VRW + bias instability + RRW + rotor harmonics).
struct ImuAllanVarianceConfig {
    double gyro_noise_density_rad_s_sqrt_hz{0.00015};
    double gyro_bias_instability_rad_s{0.00005};
    double gyro_random_walk_rad_s2_sqrt_hz{0.00001};
    double gyro_correlation_time_s{100.0};
    double accel_noise_density_m_s2_sqrt_hz{0.0025};
    double accel_bias_instability_m_s2{0.001};
    double accel_random_walk_m_s3_sqrt_hz{0.0002};
    double accel_correlation_time_s{100.0};
    double vibration_accel_gain_m_s2{2.5};
    double vibration_gyro_gain_rad_s{0.04};
    double rotor_blade_pass_hz{180.0};
    std::uint64_t seed{0xA3E0C0DE2026ULL};
};

class AllanVarianceImuNoiseModel {
public:
    bool configure(const ImuAllanVarianceConfig& config);
    void reset();
    bool sample(const CoreAI::Vector3D& true_accel_body_m_s2,
                const CoreAI::Vector3D& true_gyro_body_rad_s,
                double dt_s,
                double throttle_fraction,
                CoreAI::Vector3D& noisy_accel_out,
                CoreAI::Vector3D& noisy_gyro_out);
    const CoreAI::Vector3D& gyro_bias_rad_s() const { return gyro_bias_; }
    const CoreAI::Vector3D& accel_bias_m_s2() const { return accel_bias_; }

private:
    double next_normal();
    double next_uniform_open();

    ImuAllanVarianceConfig config_{};
    std::array<std::uint64_t, 4U> rng_state_{};
    CoreAI::Vector3D gyro_bias_{};
    CoreAI::Vector3D accel_bias_{};
    CoreAI::Vector3D gyro_rrw_{};
    CoreAI::Vector3D accel_rrw_{};
    double phase_rad_{0.0};
    bool has_spare_normal_{false};
    double spare_normal_{0.0};
    bool configured_{false};
};

// First-order ESC + rotor spin-up lag filter (default tau = 15 ms).
class EscActuatorLagFilter {
public:
    static constexpr std::size_t max_channels = 16U;

    bool configure(double time_constant_s = 0.015,
                   std::size_t channel_count = 8U,
                   double min_output = 0.0,
                   double max_output = 1.0);
    void reset(double initial_value = 0.0);
    bool step(const double* commands, std::size_t count, double dt_s, double* outputs);
    bool step_f32(const float* commands, std::size_t count, double dt_s, float* outputs);

    double output(std::size_t channel) const;
    double time_constant_s() const { return tau_s_; }
    std::size_t channel_count() const { return channel_count_; }
    bool configured() const { return configured_; }

private:
    std::array<double, max_channels> state_{};
    double tau_s_{0.015};
    std::size_t channel_count_{8U};
    double min_output_{0.0};
    double max_output_{1.0};
    bool configured_{false};
};

} // namespace Platform

#endif
