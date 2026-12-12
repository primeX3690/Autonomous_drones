#ifdef NDEBUG
#undef NDEBUG
#endif
#include "platform/mavlink_hil_bridge.hpp"
#include "platform/realtime_timer.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>

int main() {
    // 1. MAVLink v2 wire codec + streaming parser verification (Loopback + UART + UDP).
    Platform::LoopbackHilTransport loopback;
    Platform::MavlinkHilBridge bridge;
    assert(bridge.attach(&loopback, 1U, 1U));

    Platform::HilSensorMessage sensor_tx{};
    sensor_tx.time_usec = 123456789ULL;
    sensor_tx.xacc = 0.12F;
    sensor_tx.yacc = -0.34F;
    sensor_tx.zacc = -9.81F;
    sensor_tx.xgyro = 0.01F;
    sensor_tx.ygyro = -0.02F;
    sensor_tx.zgyro = 0.03F;
    sensor_tx.abs_pressure = 1012.5F;
    sensor_tx.temperature = 27.5F;
    sensor_tx.fields_updated = 0x1FFFU;
    sensor_tx.id = 0U;

    Platform::HilGpsMessage gps_tx{};
    gps_tx.time_usec = 123456800ULL;
    gps_tx.lat = 286139390;
    gps_tx.lon = 772090210;
    gps_tx.alt = 216000;
    gps_tx.eph = 85U;
    gps_tx.epv = 120U;
    gps_tx.vel = 1520U;
    gps_tx.vn = 1500;
    gps_tx.ve = 240;
    gps_tx.vd = -10;
    gps_tx.cog = 910U;
    gps_tx.fix_type = 3U;
    gps_tx.satellites_visible = 14U;

    Platform::HilActuatorControlsMessage act_tx{};
    act_tx.time_usec = 123456900ULL;
    act_tx.flags = 1ULL;
    act_tx.controls[0] = 0.55F;
    act_tx.controls[1] = 0.52F;
    act_tx.controls[2] = 0.48F;
    act_tx.controls[3] = 0.51F;
    act_tx.mode = 128U;

    {
        Platform::RealtimeAllocationGuard guard;
        assert(bridge.send_hil_sensor(sensor_tx));
        assert(bridge.send_hil_gps(gps_tx));
        assert(bridge.send_hil_actuator_controls(act_tx));
        assert(bridge.poll(2048U) == 3U);
        assert(!guard.violated());
    }

    assert(bridge.has_sensor());
    assert(bridge.has_gps());
    assert(bridge.has_actuator_controls());
    assert(bridge.parser_stats().frames_decoded == 3ULL);
    assert(bridge.parser_stats().crc_errors == 0ULL);
    assert(bridge.latest_sensor().time_usec == sensor_tx.time_usec);
    assert(std::abs(bridge.latest_sensor().zacc - sensor_tx.zacc) < 1e-5F);
    assert(bridge.latest_gps().lat == gps_tx.lat);
    assert(bridge.latest_gps().satellites_visible == 14U);
    assert(std::abs(bridge.latest_actuator_controls().controls[0] - 0.55F) < 1e-6F);
    assert(bridge.latest_actuator_controls().controls[15] == 0.0F);
    assert(bridge.latest_actuator_controls().mode == 128U);

    // Verify CRC error rejection on corrupted wire frame.
    std::array<std::uint8_t, Platform::mavlink_v2_max_frame_len> raw{};
    std::size_t raw_len = 0U;
    assert(Platform::MavlinkV2Codec::encode_hil_gps(gps_tx, 1U, 1U, 0U, raw, raw_len));
    assert(raw[0] == Platform::mavlink_v2_stx);
    raw[12] ^= 0x55U;
    Platform::MavlinkV2Parser parser;
    Platform::MavlinkV2Frame frame{};
    bool decoded = false;
    for (std::size_t i = 0U; i < raw_len; ++i) {
        if (parser.feed_byte(raw[i], frame)) decoded = true;
    }
    assert(!decoded);
    assert(parser.stats().crc_errors == 1ULL);

    // 2. UART BSP ring-buffer HIL bridge test.
    Platform::UartHilTransport uart;
    assert(uart.init(921600U, true));
    Platform::MavlinkHilBridge uart_bridge;
    assert(uart_bridge.attach(&uart, 1U, 1U));
    assert(uart_bridge.send_hil_sensor(sensor_tx));
    assert(uart_bridge.poll(1024U) == 1U);
    assert(uart_bridge.has_sensor());
    assert(uart_bridge.latest_sensor().time_usec == sensor_tx.time_usec);

    // 3. UDP socket loopback test on 127.0.0.1 (ephemeral ports).
    Platform::UdpHilTransport udp_sim;
    Platform::UdpHilTransport udp_fcu;
    if (udp_fcu.open("127.0.0.1", 14591U, "127.0.0.1", 14590U) &&
        udp_sim.open("127.0.0.1", 14590U, "127.0.0.1", 14591U)) {
        Platform::MavlinkHilBridge sim_bridge;
        Platform::MavlinkHilBridge fcu_bridge;
        assert(sim_bridge.attach(&udp_sim, 1U, 200U));
        assert(fcu_bridge.attach(&udp_fcu, 1U, 1U));
        assert(sim_bridge.send_hil_sensor(sensor_tx));
        assert(fcu_bridge.poll(1024U) == 1U);
        assert(fcu_bridge.has_sensor());
        assert(fcu_bridge.send_hil_actuator_controls(act_tx));
        assert(sim_bridge.poll(1024U) == 1U);
        assert(sim_bridge.has_actuator_controls());
        assert(std::abs(sim_bridge.latest_actuator_controls().controls[0] - 0.55F) < 1e-6F);
    }

    // 4. Allan-Variance IMU vibration noise model test.
    Platform::AllanVarianceImuNoiseModel imu_noise;
    Platform::ImuAllanVarianceConfig imu_cfg{};
    assert(imu_noise.configure(imu_cfg));
    double sq_err_idle = 0.0;
    double sq_err_full = 0.0;
    const CoreAI::Vector3D true_acc{0.0, 0.0, -9.80665};
    const CoreAI::Vector3D true_gyro{0.0, 0.0, 0.0};
    for (int i = 0; i < 500; ++i) {
        CoreAI::Vector3D na{}, ng{};
        assert(imu_noise.sample(true_acc, true_gyro, 0.0002, 0.0, na, ng));
        const double dz = na.z - true_acc.z;
        sq_err_idle += (na.x * na.x + na.y * na.y + dz * dz);
    }
    imu_noise.reset();
    for (int i = 0; i < 500; ++i) {
        CoreAI::Vector3D na{}, ng{};
        assert(imu_noise.sample(true_acc, true_gyro, 0.0002, 1.0, na, ng));
        const double dz = na.z - true_acc.z;
        sq_err_full += (na.x * na.x + na.y * na.y + dz * dz);
    }
    assert(sq_err_full > sq_err_idle * 2.0);

    // 5. 15ms first-order ESC lag step response test at 5 kHz (dt = 0.2 ms).
    Platform::EscActuatorLagFilter esc_lag;
    assert(esc_lag.configure(0.015, 4U, 0.0, 1.0));
    const std::array<double, 4U> step_cmd{1.0, 0.5, 0.25, 0.0};
    std::array<double, 4U> esc_out{};
    // 75 steps * 0.0002s = 0.015s = 1 * tau -> output should equal 1 - e^-1 (~0.63212).
    for (int step = 0; step < 75; ++step) {
        assert(esc_lag.step(step_cmd.data(), 4U, 0.0002, esc_out.data()));
    }
    const double expected_1tau = 1.0 - std::exp(-1.0);
    assert(std::abs(esc_out[0] - expected_1tau) < 1e-4);
    assert(std::abs(esc_out[1] - 0.5 * expected_1tau) < 1e-4);
    assert(std::abs(esc_out[2] - 0.25 * expected_1tau) < 1e-4);
    assert(esc_out[3] == 0.0);

    return 0;
}
