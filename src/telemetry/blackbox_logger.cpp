#include "telemetry/blackbox_logger.hpp"

#include <chrono>
#include <cstring>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace Telemetry {

BlackboxFrame make_blackbox_frame(std::uint64_t timestamp_us,
                                  const CoreAI::Vector3D& accel_body_m_s2,
                                  const CoreAI::Vector3D& gyro_body_rad_s,
                                  const CoreAI::NavigationEkf& ekf,
                                  const CoreAI::MixerAllocationResult& mixer_result,
                                  const Safety::FailsafeDecision& failsafe,
                                  const Safety::ArmingStatus& arming) {
    BlackboxFrame frame{};
    frame.timestamp_us = timestamp_us;
    frame.accel_body_m_s2[0] = static_cast<float>(accel_body_m_s2.x);
    frame.accel_body_m_s2[1] = static_cast<float>(accel_body_m_s2.y);
    frame.accel_body_m_s2[2] = static_cast<float>(accel_body_m_s2.z);
    frame.gyro_body_rad_s[0] = static_cast<float>(gyro_body_rad_s.x);
    frame.gyro_body_rad_s[1] = static_cast<float>(gyro_body_rad_s.y);
    frame.gyro_body_rad_s[2] = static_cast<float>(gyro_body_rad_s.z);

    const auto& est = ekf.estimate();
    frame.position_ned_m[0] = static_cast<float>(est.position_ned_m.x);
    frame.position_ned_m[1] = static_cast<float>(est.position_ned_m.y);
    frame.position_ned_m[2] = static_cast<float>(est.position_ned_m.z);
    frame.velocity_ned_m_s[0] = static_cast<float>(est.velocity_ned_m_s.x);
    frame.velocity_ned_m_s[1] = static_cast<float>(est.velocity_ned_m_s.y);
    frame.velocity_ned_m_s[2] = static_cast<float>(est.velocity_ned_m_s.z);
    frame.attitude_quat[0] = static_cast<float>(est.attitude_body_to_ned.w);
    frame.attitude_quat[1] = static_cast<float>(est.attitude_body_to_ned.x);
    frame.attitude_quat[2] = static_cast<float>(est.attitude_body_to_ned.y);
    frame.attitude_quat[3] = static_cast<float>(est.attitude_body_to_ned.z);

    const auto& diag = ekf.diagnostics();
    frame.gnss_mahalanobis_sq = static_cast<float>(diag.last_gnss_mahalanobis_sq);
    frame.mag_mahalanobis_sq = static_cast<float>(diag.last_mag_mahalanobis_sq);

    for (std::size_t i = 0U; i < 8U; ++i) {
        frame.wpca_actuators[i] = static_cast<float>(mixer_result.commands[i]);
    }

    std::uint32_t flags = BlackboxFlagNone;
    if (diag.gnss_isolated) flags |= BlackboxFlagGnssIsolated;
    if (diag.mag_isolated) flags |= BlackboxFlagMagIsolated;
    if (diag.imu_shock_active) flags |= BlackboxFlagImuShockActive;
    if (diag.backup_imu_active) flags |= BlackboxFlagBackupImuActive;
    if (mixer_result.yaw_authority_shed) flags |= BlackboxFlagYawShed;
    if (failsafe.geofence_breached) flags |= BlackboxFlagGeofenceBreached;
    if (failsafe.esc_motor_kill) flags |= BlackboxFlagEscKilled;
    frame.spoofing_flags = flags;

    frame.nav_mode = static_cast<std::uint8_t>(diag.mode);
    frame.failsafe_tier = static_cast<std::uint8_t>(failsafe.tier);
    frame.armed = arming.armed ? 1U : 0U;
    frame.parachute_triggered = failsafe.parachute_deploy_trigger ? 1U : 0U;
    return frame;
}

BlackboxLogger::~BlackboxLogger() {
    stop();
}

bool BlackboxLogger::start(const char* file_path, std::uint32_t sample_rate_hz) {
    if (running_.load(std::memory_order_acquire) || file_path == nullptr || file_path[0] == '\0') {
        return false;
    }

    std::FILE* opened = std::fopen(file_path, "wb");
    if (opened == nullptr) return false;

    BlackboxFileHeader header{};
    header.magic = blackbox_file_magic;
    header.version = blackbox_format_version;
    header.frame_size = static_cast<std::uint16_t>(sizeof(BlackboxFrame));
    header.sample_rate_hz = sample_rate_hz == 0U ? 5000U : sample_rate_hz;
    if (std::fwrite(&header, sizeof(header), 1U, opened) != 1U) {
        std::fclose(opened);
        return false;
    }

    head_.store(0U, std::memory_order_relaxed);
    tail_.store(0U, std::memory_order_relaxed);
    pushed_frames_.store(0ULL, std::memory_order_relaxed);
    written_frames_.store(0ULL, std::memory_order_relaxed);
    dropped_frames_.store(0ULL, std::memory_order_relaxed);
    file_ = opened;
    running_.store(true, std::memory_order_release);
    writer_thread_ = std::thread(&BlackboxLogger::writer_loop, this);
    return true;
}

void BlackboxLogger::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) {
        if (writer_thread_.joinable()) {
            writer_thread_.join();
        }
        return;
    }
    if (writer_thread_.joinable()) {
        writer_thread_.join();
    }
    if (file_ != nullptr) {
        std::fflush(file_);
        std::fclose(file_);
        file_ = nullptr;
    }
}

bool BlackboxLogger::push_frame(const BlackboxFrame& frame) noexcept {
    if (!running_.load(std::memory_order_relaxed)) return false;

    const std::size_t current_head = head_.load(std::memory_order_relaxed);
    const std::size_t next_head = (current_head + 1U) & ring_mask;
    const std::size_t current_tail = tail_.load(std::memory_order_acquire);
    if (next_head == current_tail) {
        dropped_frames_.fetch_add(1ULL, std::memory_order_relaxed);
        return false;
    }

    ring_[current_head] = frame;
    head_.store(next_head, std::memory_order_release);
    pushed_frames_.fetch_add(1ULL, std::memory_order_relaxed);
    return true;
}

std::size_t BlackboxLogger::drain_batch() {
    if (file_ == nullptr) return 0U;
    std::array<BlackboxFrame, 128U> batch{};
    std::size_t total_written = 0U;

    while (true) {
        const std::size_t current_head = head_.load(std::memory_order_acquire);
        std::size_t current_tail = tail_.load(std::memory_order_relaxed);
        if (current_tail == current_head) break;

        std::size_t count = 0U;
        while (current_tail != current_head && count < batch.size()) {
            batch[count++] = ring_[current_tail];
            current_tail = (current_tail + 1U) & ring_mask;
        }
        tail_.store(current_tail, std::memory_order_release);

        if (count > 0U) {
            const std::size_t wrote = std::fwrite(batch.data(), sizeof(BlackboxFrame), count, file_);
            written_frames_.fetch_add(static_cast<std::uint64_t>(wrote), std::memory_order_relaxed);
            total_written += wrote;
        }
    }
    return total_written;
}

void BlackboxLogger::writer_loop() {
#ifdef _WIN32
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
    while (running_.load(std::memory_order_acquire)) {
        const std::size_t drained = drain_batch();
        if (drained == 0U) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    // Final drain on shutdown so no buffered telemetry is lost.
    (void)drain_batch();
    if (file_ != nullptr) {
        std::fflush(file_);
    }
}

} // namespace Telemetry
