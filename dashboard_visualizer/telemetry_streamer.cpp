#include "telemetry_streamer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <cstring>

namespace Dashboard {

bool TelemetryStreamer::serialize_packet(const TelemetryPacket& packet,
                                         std::uint8_t* output,
                                         std::size_t capacity,
                                         std::size_t& output_size) const {
    output_size = 0;
    if (output == nullptr || capacity < sizeof(packet) ||
        !std::isfinite(packet.timestamp_s) ||
        !std::isfinite(packet.temperature_c) ||
        !std::isfinite(packet.bus_voltage_v) ||
        !std::isfinite(packet.snr_db)) return false;
    std::memcpy(output, &packet, sizeof(packet));
    output_size = sizeof(packet);
    return true;
}

bool TelemetryStreamer::serialize_snapshot_json(
    const DashboardSnapshot& snapshot, std::string& output) const {
    output.clear();
    const std::array<double, 21> values{{
        snapshot.timestamp_s, snapshot.roll_deg, snapshot.pitch_deg,
        snapshot.yaw_deg, snapshot.airspeed_m_s, snapshot.altitude_m,
        snapshot.latitude_deg, snapshot.longitude_deg, snapshot.temperature_c,
        snapshot.bus_voltage_v, snapshot.propulsion_health_pct,
        snapshot.battery_soc_pct, snapshot.structural_load_g, snapshot.snr_db,
        snapshot.packet_loss_pct, snapshot.communication_latency_ms,
        snapshot.generation_latency_ms, snapshot.ekf_covariance[0],
        snapshot.ekf_covariance[1], snapshot.ekf_covariance[2],
        static_cast<double>(snapshot.sequence)
    }};
    const bool finite_values = std::all_of(
        values.begin(), values.end(),
        [](double value) { return std::isfinite(value); });
    const bool valid_sensor_states = std::all_of(
        snapshot.sensor_check_status.begin(), snapshot.sensor_check_status.end(),
        [](std::uint8_t state) { return state <= 1U; });
    const bool valid_edge_states = std::all_of(
        snapshot.edge_severity.begin(), snapshot.edge_severity.end(),
        [](std::uint8_t severity) { return severity <= 4U; });
    const bool valid_fail_safe_states = std::all_of(
        snapshot.fail_safe_status.begin(), snapshot.fail_safe_status.end(),
        [](std::uint8_t status) { return status <= 2U; });
    if (!finite_values || !valid_sensor_states || !valid_edge_states ||
        !valid_fail_safe_states || snapshot.supervisor_state > 4U ||
        snapshot.pqc_status > 2U || snapshot.packet_loss_pct < 0.0 ||
        snapshot.packet_loss_pct > 100.0 ||
        snapshot.propulsion_health_pct < 0.0 ||
        snapshot.propulsion_health_pct > 100.0 ||
        snapshot.battery_soc_pct < 0.0 || snapshot.battery_soc_pct > 100.0 ||
        snapshot.communication_latency_ms < 0.0 ||
        snapshot.generation_latency_ms < 0.0 ||
        !snapshot.simulation_only || snapshot.engine_connected) return false;

    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::setprecision(17)
         << "{\"schema_version\":1,\"timestamp_s\":" << snapshot.timestamp_s
         << ",\"sequence\":" << snapshot.sequence
         << ",\"flight\":{\"roll_deg\":" << snapshot.roll_deg
         << ",\"pitch_deg\":" << snapshot.pitch_deg
         << ",\"yaw_deg\":" << snapshot.yaw_deg
         << ",\"airspeed_m_s\":" << snapshot.airspeed_m_s
         << ",\"altitude_m\":" << snapshot.altitude_m
         << ",\"latitude_deg\":" << snapshot.latitude_deg
         << ",\"longitude_deg\":" << snapshot.longitude_deg << "}"
         << ",\"system_health\":{\"temperature_c\":" << snapshot.temperature_c
         << ",\"bus_voltage_v\":" << snapshot.bus_voltage_v
         << ",\"propulsion_health_pct\":" << snapshot.propulsion_health_pct
         << ",\"battery_soc_pct\":" << snapshot.battery_soc_pct
         << ",\"structural_load_g\":" << snapshot.structural_load_g << "}"
         << ",\"ekf_covariance\":["
         << snapshot.ekf_covariance[0] << ','
         << snapshot.ekf_covariance[1] << ','
         << snapshot.ekf_covariance[2] << ']'
         << ",\"sensor_check_status\":[";
    for (std::size_t i = 0; i < snapshot.sensor_check_status.size(); ++i) {
        if (i != 0) json << ',';
        json << static_cast<unsigned int>(snapshot.sensor_check_status[i]);
    }
    json << "],\"edge_severity\":[";
    for (std::size_t i = 0; i < snapshot.edge_severity.size(); ++i) {
        if (i != 0) json << ',';
        json << static_cast<unsigned int>(snapshot.edge_severity[i]);
    }
    json << "],\"fail_safe_status\":[";
    for (std::size_t i = 0; i < snapshot.fail_safe_status.size(); ++i) {
        if (i != 0) json << ',';
        json << static_cast<unsigned int>(snapshot.fail_safe_status[i]);
    }
    json << "],\"safety_supervisor_state\":"
         << static_cast<unsigned int>(snapshot.supervisor_state)
         << ",\"communications\":{\"snr_db\":" << snapshot.snr_db
         << ",\"packet_loss_pct\":" << snapshot.packet_loss_pct
         << ",\"latency_ms\":" << snapshot.communication_latency_ms << "}"
         << ",\"pqc_status\":" << static_cast<unsigned int>(snapshot.pqc_status)
         << ",\"performance\":{\"generation_latency_ms\":"
         << snapshot.generation_latency_ms << ",\"budget_us\":200}"
         << ",\"registered_counts\":{\"sensor_checks\":"
         << independent_sensor_check_count << ",\"edge_cases\":" << edge_case_count
         << ",\"fail_safe_policies\":" << fail_safe_policy_count << '}'
         << ",\"simulation_only\":true,\"engine_connected\":false}";
    output = json.str();
    return true;
}
}
