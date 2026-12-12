#ifndef TELEMETRY_BLACKBOX_LOGGER_HPP
#define TELEMETRY_BLACKBOX_LOGGER_HPP

#include "core_ai/flight_dynamics/control_allocation.hpp"
#include "core_ai/sensor_fusion/navigation_ekf.hpp"
#include "safety/arming_guard.hpp"
#include "safety/failsafe_manager.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <thread>

namespace Telemetry {

inline constexpr std::uint32_t blackbox_file_magic = 0x58424541U; // "AEBX" little-endian
inline constexpr std::uint16_t blackbox_format_version = 1U;
inline constexpr std::size_t blackbox_ring_capacity = 16384U; // Power of 2 for SPSC bitmasking

enum BlackboxFlagBit : std::uint32_t {
    BlackboxFlagNone = 0U,
    BlackboxFlagGnssIsolated = 1U << 0U,
    BlackboxFlagMagIsolated = 1U << 1U,
    BlackboxFlagImuShockActive = 1U << 2U,
    BlackboxFlagBackupImuActive = 1U << 3U,
    BlackboxFlagYawShed = 1U << 4U,
    BlackboxFlagGeofenceBreached = 1U << 5U,
    BlackboxFlagEscKilled = 1U << 6U
};

#pragma pack(push, 1)
struct BlackboxFileHeader {
    std::uint32_t magic{blackbox_file_magic};
    std::uint16_t version{blackbox_format_version};
    std::uint16_t frame_size{120U};
    std::uint32_t sample_rate_hz{5000U};
    std::uint32_t reserved{0U};
};

struct BlackboxFrame {
    std::uint64_t timestamp_us{0ULL};
    float accel_body_m_s2[3]{};
    float gyro_body_rad_s[3]{};
    float position_ned_m[3]{};
    float velocity_ned_m_s[3]{};
    float attitude_quat[4]{1.0F, 0.0F, 0.0F, 0.0F};
    float gnss_mahalanobis_sq{0.0F};
    float mag_mahalanobis_sq{0.0F};
    float wpca_actuators[8]{};
    std::uint32_t spoofing_flags{0U};
    std::uint8_t nav_mode{0U};
    std::uint8_t failsafe_tier{0U};
    std::uint8_t armed{0U};
    std::uint8_t parachute_triggered{0U};
};
#pragma pack(pop)

static_assert(sizeof(BlackboxFileHeader) == 16U, "BlackboxFileHeader must be 16 bytes");
static_assert(sizeof(BlackboxFrame) == 120U, "BlackboxFrame must be 120 bytes");

// Helper to pack a BlackboxFrame with zero dynamic allocation.
BlackboxFrame make_blackbox_frame(std::uint64_t timestamp_us,
                                  const CoreAI::Vector3D& accel_body_m_s2,
                                  const CoreAI::Vector3D& gyro_body_rad_s,
                                  const CoreAI::NavigationEkf& ekf,
                                  const CoreAI::MixerAllocationResult& mixer_result,
                                  const Safety::FailsafeDecision& failsafe,
                                  const Safety::ArmingStatus& arming);

// Single-Producer Single-Consumer (SPSC) lock-free ring-buffer binary blackbox recorder.
// Producer (push_frame) is wait-free and performs zero heap allocations or mutex locks.
class BlackboxLogger {
public:
    BlackboxLogger() = default;
    ~BlackboxLogger();

    BlackboxLogger(const BlackboxLogger&) = delete;
    BlackboxLogger& operator=(const BlackboxLogger&) = delete;

    bool start(const char* file_path, std::uint32_t sample_rate_hz = 5000U);
    void stop();
    bool is_running() const { return running_.load(std::memory_order_acquire); }

    // Wait-free, lock-free, zero-allocation fast-loop producer method.
    bool push_frame(const BlackboxFrame& frame) noexcept;

    std::uint64_t pushed_frames() const { return pushed_frames_.load(std::memory_order_relaxed); }
    std::uint64_t written_frames() const { return written_frames_.load(std::memory_order_relaxed); }
    std::uint64_t dropped_frames() const { return dropped_frames_.load(std::memory_order_relaxed); }

private:
    void writer_loop();
    std::size_t drain_batch();

    static constexpr std::size_t ring_mask = blackbox_ring_capacity - 1U;
    static_assert((blackbox_ring_capacity & ring_mask) == 0U, "Ring capacity must be power of two");

    std::array<BlackboxFrame, blackbox_ring_capacity> ring_{};
    alignas(64) std::atomic<std::size_t> head_{0U};
    alignas(64) std::atomic<std::size_t> tail_{0U};
    std::atomic<std::uint64_t> pushed_frames_{0ULL};
    std::atomic<std::uint64_t> written_frames_{0ULL};
    std::atomic<std::uint64_t> dropped_frames_{0ULL};
    std::atomic<bool> running_{false};
    std::FILE* file_{nullptr};
    std::thread writer_thread_{};
};

} // namespace Telemetry

#endif
