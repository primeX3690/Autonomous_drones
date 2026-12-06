#ifndef MISSION_EXECUTOR_HPP
#define MISSION_EXECUTOR_HPP

#include "mission/mission_types.hpp"
#include <optional>

namespace Mission {

// Software-in-the-loop mission state machine. It produces mission status and
// safe-state recommendations only; it has no actuator or flight-control API.
class MissionExecutor {
public:
    bool load_and_validate(const MissionDefinition& mission, std::string& reason);
    MissionUpdate start(const MissionHealth& health);
    MissionUpdate update(const Point2D& simulated_position, const MissionHealth& health);
    MissionUpdate update_3d(const Point3D& simulated_position, const MissionHealth& health);
    const MissionDefinition* mission() const { return loaded_ ? &mission_ : nullptr; }
    MissionState state() const { return state_; }

private:
    MissionUpdate snapshot(const std::string& reason, bool review = false) const;
    void enter_safe_hold(const std::string& reason);
    MissionDefinition mission_{};
    MissionState state_{MissionState::Idle};
    std::size_t active_waypoint_{0};
    std::optional<Point3D> boundary_diversion_{};
    bool diversion_cooldown_{false};
    bool loaded_{false};
};

const char* to_string(MissionKind kind);
const char* to_string(MissionState state);

} // namespace Mission
#endif
