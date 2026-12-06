#include "mission/mission_executor.hpp"
#include "mission/route_planner.hpp"

#include <cmath>

namespace Mission {

const char* to_string(MissionKind kind) {
    switch (kind) {
        case MissionKind::MaritimePatrol: return "MARITIME_PATROL";
        case MissionKind::SearchAndRescue: return "SEARCH_AND_RESCUE";
        case MissionKind::InfrastructureInspection: return "INFRASTRUCTURE_INSPECTION";
        case MissionKind::LogisticsTransfer: return "LOGISTICS_TRANSFER";
        case MissionKind::CommunicationsRelay: return "COMMUNICATIONS_RELAY";
    }
    return "UNKNOWN";
}

const char* to_string(MissionState state) {
    switch (state) {
        case MissionState::Idle: return "IDLE";
        case MissionState::PreflightAccepted: return "PREFLIGHT_ACCEPTED";
        case MissionState::Enroute: return "ENROUTE";
        case MissionState::OnStation: return "ON_STATION";
        case MissionState::ReturnToBase: return "RETURN_TO_BASE";
        case MissionState::Landed: return "LANDED";
        case MissionState::SafeHold: return "SAFE_HOLD";
        case MissionState::Aborted: return "ABORTED";
    }
    return "UNKNOWN";
}

bool MissionExecutor::load_and_validate(const MissionDefinition& mission, std::string& reason) {
    const auto validation = RoutePlanner::validate(mission);
    reason = validation.reason;
    if (!validation.valid) {
        loaded_ = false;
        state_ = MissionState::Idle;
        return false;
    }
    mission_ = mission;
    active_waypoint_ = 0U;
    boundary_diversion_.reset();
    diversion_cooldown_ = false;
    loaded_ = true;
    state_ = MissionState::PreflightAccepted;
    return true;
}

MissionUpdate MissionExecutor::snapshot(const std::string& reason, bool review) const {
    MissionUpdate result;
    result.state = state_;
    result.active_waypoint = active_waypoint_;
    result.completed_waypoints = active_waypoint_;
    result.mission_complete = state_ == MissionState::Landed;
    result.human_review_required = review;
    result.virtual_diversion_active = boundary_diversion_.has_value();
    if (boundary_diversion_) result.virtual_diversion_waypoint = *boundary_diversion_;
    result.reason = reason;
    return result;
}

void MissionExecutor::enter_safe_hold(const std::string&) {
    state_ = MissionState::SafeHold;
}

MissionUpdate MissionExecutor::start(const MissionHealth& health) {
    if (!loaded_) {
        state_ = MissionState::Aborted;
        return snapshot("No validated mission is loaded", true);
    }
    if (!health.navigation_valid || !health.structure_healthy || !health.power_healthy ||
        !health.sensors_valid || !health.obstacle_clear ||
        !std::isfinite(health.reserve_fraction) || health.reserve_fraction < 0.0 ||
        health.reserve_fraction > 1.0) {
        enter_safe_hold("Preflight health gate failed; software mission held for human review");
        return snapshot("Preflight health gate failed; software mission held for human review", true);
    }
    if (!health.communications_authenticated || health.operator_abort) {
        state_ = MissionState::ReturnToBase;
        return snapshot(health.operator_abort
            ? "Operator abort requested; simulate return-to-base on the prevalidated route"
            : "Authenticated command link unavailable; simulate return-to-base on the prevalidated route", true);
    }
    if (health.reserve_fraction < mission_.required_reserve_fraction) {
        state_ = MissionState::ReturnToBase;
        return snapshot("Energy reserve below mission minimum; simulate return-to-base on the prevalidated route", true);
    }
    state_ = MissionState::Enroute;
    return snapshot("Preflight accepted; software mission execution started");
}

MissionUpdate MissionExecutor::update(const Point2D& simulated_position, const MissionHealth& health) {
    return update_3d(Point3D{simulated_position.east_m, simulated_position.north_m, 0.0}, health);
}

MissionUpdate MissionExecutor::update_3d(const Point3D& simulated_position, const MissionHealth& health) {
    if (!loaded_) return snapshot("No validated mission is loaded", true);
    if (state_ == MissionState::Idle || state_ == MissionState::Landed ||
        state_ == MissionState::Aborted || state_ == MissionState::SafeHold) {
        return snapshot("Mission is not in an executable state", state_ != MissionState::Landed);
    }
    if (!std::isfinite(simulated_position.east_m) ||
        !std::isfinite(simulated_position.north_m) ||
        !std::isfinite(simulated_position.altitude_m)) {
        enter_safe_hold("Invalid simulated position; hold and request human review");
        return snapshot("Invalid simulated position; hold and request human review", true);
    }
    if (!RoutePlanner::point_inside_geofence(
            simulated_position, mission_.approved_geofence,
            mission_.minimum_altitude_m, mission_.maximum_altitude_m)) {
        enter_safe_hold("Simulated position is outside the approved 3-D geofence");
        return snapshot("Simulated position is outside the approved 3-D geofence", true);
    }
    if (!health.structure_healthy || !health.power_healthy || !health.navigation_valid ||
        !health.sensors_valid || !health.obstacle_clear || !std::isfinite(health.reserve_fraction) ||
        health.reserve_fraction < 0.0 || health.reserve_fraction > 1.0) {
        enter_safe_hold("Critical health, navigation, obstacle or data-validity gate failed");
        return snapshot("Critical health, navigation, obstacle or data-validity gate failed", true);
    }
    if (health.operator_abort) {
        state_ = MissionState::ReturnToBase;
    } else if (!health.communications_authenticated ||
               health.reserve_fraction < mission_.required_reserve_fraction) {
        state_ = MissionState::ReturnToBase;
    }

    if (state_ == MissionState::ReturnToBase) {
        const Point3D home{mission_.home.east_m, mission_.home.north_m,
                           mission_.home_altitude_m};
        if (RoutePlanner::distance_m(simulated_position, home) <= 75.0) {
            state_ = MissionState::Landed;
            return snapshot("Home waypoint reached; simulated landing state recorded", true);
        }
        return snapshot("Return-to-base state active on prevalidated route", true);
    }

    const double boundary_distance = RoutePlanner::distance_to_geofence_boundary_m(
        Point2D{simulated_position.east_m, simulated_position.north_m},
        mission_.approved_geofence);
    if (diversion_cooldown_ &&
        boundary_distance > 2.0 * mission_.boundary_warning_distance_m) {
        diversion_cooldown_ = false;
    }
    if (boundary_diversion_) {
        if (RoutePlanner::distance_m(simulated_position, *boundary_diversion_) <= 10.0) {
            boundary_diversion_.reset();
            diversion_cooldown_ = true;
            return snapshot("Virtual boundary diversion reached; rejoining approved route");
        }
        state_ = MissionState::Enroute;
        return snapshot("Following virtual boundary-diversion waypoint");
    }
    if (!diversion_cooldown_ && active_waypoint_ < mission_.waypoints.size() &&
        boundary_distance <= mission_.boundary_warning_distance_m) {
        Point2D diversion_xy{};
        if (!RoutePlanner::create_boundary_diversion(
                Point2D{simulated_position.east_m, simulated_position.north_m},
                mission_.approved_geofence, mission_.boundary_clearance_m, diversion_xy)) {
            enter_safe_hold("Could not construct an interior boundary-diversion waypoint");
            return snapshot("Could not construct an interior boundary-diversion waypoint", true);
        }
        boundary_diversion_ = Point3D{diversion_xy.east_m, diversion_xy.north_m,
                                      simulated_position.altitude_m};
        state_ = MissionState::Enroute;
        return snapshot("Approaching geofence boundary; virtual diversion waypoint inserted");
    }

    if (active_waypoint_ >= mission_.waypoints.size()) {
        state_ = MissionState::ReturnToBase;
        return snapshot("All mission waypoints complete; return-to-base initiated");
    }

    const auto& waypoint = mission_.waypoints[active_waypoint_];
    const Point3D target{waypoint.position.east_m, waypoint.position.north_m,
                         waypoint.altitude_m};
    if (RoutePlanner::distance_m(simulated_position, target) <= waypoint.acceptance_radius_m) {
        ++active_waypoint_;
        if (active_waypoint_ >= mission_.waypoints.size()) {
            state_ = MissionState::ReturnToBase;
            return snapshot("Final mission waypoint reached; return-to-base initiated");
        }
        if (waypoint.role == WaypointRole::Observation) {
            state_ = MissionState::OnStation;
            return snapshot("Observation waypoint reached; simulated on-station event recorded");
        }
        state_ = MissionState::Enroute;
        return snapshot("Waypoint reached; proceeding to next approved waypoint");
    }
    state_ = MissionState::Enroute;
    return snapshot("Following next waypoint in the prevalidated software route");
}

} // namespace Mission
