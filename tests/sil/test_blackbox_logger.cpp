#ifdef NDEBUG
#undef NDEBUG
#endif
#include "core_ai/flight_dynamics/control_allocation.hpp"
#include "core_ai/sensor_fusion/navigation_ekf.hpp"
#include "platform/realtime_timer.hpp"
#include "safety/arming_guard.hpp"
#include "safety/failsafe_manager.hpp"
#include "telemetry/blackbox_logger.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

int main() {
    const char* log_path = "sitl_blackbox_test.bin";
    std::remove(log_path);

    CoreAI::NavigationEkf ekf;
    assert(ekf.initialize({{0.0, 0.0, -30.0}, {2.0, 0.0, 0.0}},
                          {1.0, 1.0, 1.0}, {0.2, 0.2, 0.2}));

    CoreAI::ControlMixer mixer;
    assert(mixer.configure_quad_x(0.25, 20.0, 1.5));
    CoreAI::MixerAllocationResult mix{};

    Safety::ArmingGuard arming;
    Safety::ArmingConfig arm_cfg{};
    arm_cfg.gyro_convergence_samples_required = 2U;
    assert(arming.configure(arm_cfg));
    Safety::ArmingStatus arm_status{};
    for (int i = 0; i < 3; ++i) {
        arm_status = arming.update_from_ekf(ekf, {0.0, 0.0, 0.0}, true, 24.2,
                                            1000ULL, 990ULL, 990ULL, false, true);
    }
    assert(arm_status.armed);

    Safety::FailsafeManager failsafe;
    Safety::FailsafeConfig fs_cfg{};
    fs_cfg.geofence.max_radius_m = 200.0;
    fs_cfg.geofence.max_altitude_m = 100.0;
    assert(failsafe.configure(fs_cfg));

    Telemetry::BlackboxLogger logger;
    assert(logger.start(log_path, 5000U));
    assert(logger.is_running());

    constexpr std::size_t total_frames = 400U;
    std::uint64_t producer_allocs = 0ULL;
    {
        Platform::RealtimeAllocationGuard alloc_guard;
        for (std::size_t i = 0U; i < total_frames; ++i) {
            const CoreAI::Vector3D acc{0.0, 0.0, -9.80665};
            const CoreAI::Vector3D gyro{0.01, -0.005, 0.0};
            assert(ekf.predict_imu(acc, gyro, 0.0002, 0.05));

            if (i == 150U) {
                // Inject GNSS spoofing jump -> gated & isolated.
                (void)ekf.update_gnss_position({500.0, 500.0, -30.0}, {1.0, 1.0, 1.0});
            }
            if (i == 250U) {
                // Simulate motor 0 loss -> WPCA sheds yaw and redistributes thrust.
                (void)mixer.set_actuator_health(0U, 0.0);
            }
            assert(mixer.allocate({0.1, -0.1, 0.2, 24.0}, mix));

            Safety::FailsafeInputs fs_in{};
            fs_in.position_ned_m = ekf.estimate().position_ned_m;
            fs_in.attitude_body_to_ned = ekf.estimate().attitude_body_to_ned;
            fs_in.battery_voltage_v = 24.0;
            fs_in.failed_actuator_count = i >= 350U ? 2U : (i >= 250U ? 1U : 0U);
            fs_in.armed = true;
            const auto fs_dec = failsafe.evaluate(fs_in);

            const auto frame = Telemetry::make_blackbox_frame(
                static_cast<std::uint64_t>(i) * 200ULL,
                acc, gyro, ekf, mix, fs_dec, arm_status);
            assert(logger.push_frame(frame));
        }
        producer_allocs = alloc_guard.allocations();
    }

    assert(producer_allocs == 0ULL);
    logger.stop();
    assert(!logger.is_running());
    assert(logger.pushed_frames() == total_frames);
    assert(logger.written_frames() == total_frames);
    assert(logger.dropped_frames() == 0ULL);

    // Read back binary file and validate header + key telemetry frames.
    std::FILE* f = std::fopen(log_path, "rb");
    assert(f != nullptr);
    Telemetry::BlackboxFileHeader hdr{};
    assert(std::fread(&hdr, sizeof(hdr), 1U, f) == 1U);
    assert(hdr.magic == Telemetry::blackbox_file_magic);
    assert(hdr.version == Telemetry::blackbox_format_version);
    assert(hdr.frame_size == sizeof(Telemetry::BlackboxFrame));
    assert(hdr.sample_rate_hz == 5000U);

    std::vector<Telemetry::BlackboxFrame> read_frames(total_frames);
    assert(std::fread(read_frames.data(), sizeof(Telemetry::BlackboxFrame), total_frames, f) == total_frames);
    std::fclose(f);

    assert(read_frames[0].timestamp_us == 0ULL);
    assert(read_frames[0].armed == 1U);
    assert((read_frames[150].spoofing_flags & Telemetry::BlackboxFlagGnssIsolated) != 0U);
    assert((read_frames[250].spoofing_flags & Telemetry::BlackboxFlagYawShed) != 0U);
    assert(read_frames[250].wpca_actuators[0] == 0.0F);
    assert(read_frames[350].failsafe_tier == static_cast<std::uint8_t>(Safety::FailsafeTier::Stage2_FlightTermination));
    assert(read_frames[350].parachute_triggered == 1U);
    assert((read_frames[350].spoofing_flags & Telemetry::BlackboxFlagEscKilled) != 0U);

    std::remove(log_path);
    return 0;
}
