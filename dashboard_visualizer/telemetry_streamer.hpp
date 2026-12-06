#ifndef TELEMETRY_STREAMER_HPP
#define TELEMETRY_STREAMER_HPP
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
namespace Dashboard {
inline constexpr std::size_t independent_sensor_check_count = 8;
inline constexpr std::size_t edge_case_count = 34;
inline constexpr std::size_t fail_safe_policy_count = 15;

struct TelemetryPacket {
    double timestamp_s{0};
    double temperature_c{0};
    double bus_voltage_v{0};
    double snr_db{0};
    std::uint32_t sequence{0};
};

struct DashboardSnapshot {
    double timestamp_s{0};
    std::uint32_t sequence{0};
    double roll_deg{0};
    double pitch_deg{0};
    double yaw_deg{0};
    double airspeed_m_s{0};
    double altitude_m{0};
    double latitude_deg{0};
    double longitude_deg{0};
    double temperature_c{0};
    double bus_voltage_v{0};
    double propulsion_health_pct{100};
    double battery_soc_pct{100};
    double structural_load_g{1};
    double snr_db{0};
    double packet_loss_pct{0};
    double communication_latency_ms{0};
    double generation_latency_ms{0};
    std::array<double, 3> ekf_covariance{};
    std::array<std::uint8_t, independent_sensor_check_count> sensor_check_status{};
    std::array<std::uint8_t, edge_case_count> edge_severity{};
    std::array<std::uint8_t, fail_safe_policy_count> fail_safe_status{};
    std::uint8_t supervisor_state{0};
    std::uint8_t pqc_status{0};
    bool simulation_only{true};
    bool engine_connected{false};
};

class TelemetryStreamer {
public:
    void init() {}
    bool serialize_packet(const TelemetryPacket&, std::uint8_t* out,
                          std::size_t capacity, std::size_t& out_size) const;
    bool serialize_snapshot_json(const DashboardSnapshot& snapshot,
                                 std::string& output) const;
};
}
#endif
