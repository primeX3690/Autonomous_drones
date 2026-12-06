#ifndef MISSION_TYPES_HPP
#define MISSION_TYPES_HPP

#include <cstddef>
#include <string>
#include <vector>

namespace Mission {

struct Point2D {
    double east_m{0.0};
    double north_m{0.0};
};

struct Point3D {
    double east_m{0.0};
    double north_m{0.0};
    double altitude_m{0.0};
};

enum class MissionKind {
    MaritimePatrol,
    SearchAndRescue,
    InfrastructureInspection,
    LogisticsTransfer,
    CommunicationsRelay
};

enum class WaypointRole { Transit, Observation, Delivery, Recovery };

enum class MissionState {
    Idle,
    PreflightAccepted,
    Enroute,
    OnStation,
    ReturnToBase,
    Landed,
    SafeHold,
    Aborted
};

struct Waypoint {
    std::string name;
    Point2D position;
    WaypointRole role{WaypointRole::Transit};
    double acceptance_radius_m{100.0};
    double altitude_m{0.0};
};

struct MissionDefinition {
    std::string mission_id;
    MissionKind kind{MissionKind::SearchAndRescue};
    Point2D home;
    std::vector<Point2D> approved_geofence;
    std::vector<Waypoint> waypoints;
    double home_altitude_m{0.0};
    double minimum_altitude_m{-1000.0};
    double maximum_altitude_m{10000.0};
    double boundary_warning_distance_m{100.0};
    double boundary_clearance_m{40.0};
    double energy_wh_per_km{0.0};
    double available_energy_wh{0.0};
    double required_reserve_fraction{0.25};
};

struct MissionHealth {
    bool navigation_valid{true};
    bool structure_healthy{true};
    bool power_healthy{true};
    bool sensors_valid{true};
    bool communications_authenticated{true};
    bool obstacle_clear{true};
    bool operator_abort{false};
    double reserve_fraction{1.0};
};

struct MissionUpdate {
    MissionState state{MissionState::Idle};
    std::size_t active_waypoint{0};
    std::size_t completed_waypoints{0};
    bool mission_complete{false};
    bool human_review_required{false};
    bool virtual_diversion_active{false};
    Point3D virtual_diversion_waypoint{};
    std::string reason;
};

struct RouteValidation {
    bool valid{false};
    double route_distance_km{0.0};
    double estimated_energy_wh{0.0};
    std::string reason;
};

} // namespace Mission
#endif
