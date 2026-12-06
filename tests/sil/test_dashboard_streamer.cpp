#ifdef NDEBUG
#undef NDEBUG
#endif
#include "dashboard_visualizer/telemetry_streamer.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

int main() {
    Dashboard::TelemetryStreamer streamer;
    Dashboard::DashboardSnapshot snapshot;
    snapshot.timestamp_s = 1.25;
    snapshot.sequence = 42;
    snapshot.roll_deg = 1.0;
    snapshot.pitch_deg = -2.0;
    snapshot.yaw_deg = 90.0;
    snapshot.airspeed_m_s = 24.0;
    snapshot.altitude_m = 120.0;
    snapshot.latitude_deg = 0.1;
    snapshot.longitude_deg = -0.2;
    snapshot.temperature_c = 25.0;
    snapshot.bus_voltage_v = 24.0;
    snapshot.propulsion_health_pct = 98.0;
    snapshot.battery_soc_pct = 90.0;
    snapshot.structural_load_g = 2.4;
    snapshot.snr_db = 20.0;
    snapshot.packet_loss_pct = 0.5;
    snapshot.communication_latency_ms = 12.0;
    snapshot.generation_latency_ms = 0.02;
    snapshot.ekf_covariance = {0.1, 0.2, 0.3};
    snapshot.sensor_check_status[7] = 1;
    snapshot.edge_severity[33] = 4;
    snapshot.fail_safe_status[14] = 2;
    snapshot.supervisor_state = 4;

    std::string json = "stale output";
    assert(streamer.serialize_snapshot_json(snapshot, json));
    assert(json.find("\"schema_version\":1") != std::string::npos);
    assert(json.find("\"registered_counts\":{\"sensor_checks\":8,\"edge_cases\":34,\"fail_safe_policies\":15}") != std::string::npos);
    assert(json.find("\"safety_supervisor_state\":4") != std::string::npos);
    assert(json.find("\"simulation_only\":true,\"engine_connected\":false") != std::string::npos);
    assert(json.find("\"sensor_check_status\":[") != std::string::npos);
    assert(json.find("\"edge_severity\":[") != std::string::npos);
    assert(json.find("\"fail_safe_status\":[") != std::string::npos);

    snapshot.roll_deg = std::numeric_limits<double>::quiet_NaN();
    assert(!streamer.serialize_snapshot_json(snapshot, json));
    assert(json.empty());
    snapshot.roll_deg = 1.0;
    snapshot.edge_severity[0] = 5;
    assert(!streamer.serialize_snapshot_json(snapshot, json));
    snapshot.edge_severity[0] = 0;
    snapshot.simulation_only = false;
    assert(!streamer.serialize_snapshot_json(snapshot, json));
    snapshot.simulation_only = true;
    snapshot.engine_connected = true;
    assert(!streamer.serialize_snapshot_json(snapshot, json));

    Dashboard::TelemetryPacket packet{1.0, 20.0, 24.0, 18.0, 7};
    std::uint8_t bytes[sizeof(packet)]{};
    std::size_t written = 0;
    assert(streamer.serialize_packet(packet, bytes, sizeof(bytes), written));
    assert(written == sizeof(packet));
    assert(!streamer.serialize_packet(packet, bytes, sizeof(bytes) - 1, written));
    assert(written == 0);
    return 0;
}
