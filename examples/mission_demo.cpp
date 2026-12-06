#include "mission/mission_executor.hpp"
#include "mission/route_planner.hpp"

#include <iostream>
#include <string>

int main() {
    Mission::MissionDefinition plan;
    plan.mission_id = "NIIO-SAR-SIL-DEMO-01";
    plan.kind = Mission::MissionKind::SearchAndRescue;
    plan.home = {1000.0, 1000.0};
    plan.approved_geofence = {{0.0, 0.0}, {12000.0, 0.0}, {12000.0, 9000.0}, {0.0, 9000.0}};
    plan.waypoints = {
        {"Transit-to-search-area", {4200.0, 3500.0}, Mission::WaypointRole::Transit, 100.0},
        {"Search-area-alpha", {6500.0, 4200.0}, Mission::WaypointRole::Observation, 150.0},
        {"Search-area-bravo", {7900.0, 5600.0}, Mission::WaypointRole::Observation, 150.0}
    };
    plan.energy_wh_per_km = 120.0;
    plan.available_energy_wh = 5000.0;
    plan.required_reserve_fraction = 0.25;

    const auto route = Mission::RoutePlanner::validate(plan);
    if (!route.valid) {
        std::cerr << "Mission rejected: " << route.reason << '\n';
        return 1;
    }

    Mission::MissionExecutor executor;
    std::string reason;
    if (!executor.load_and_validate(plan, reason)) {
        std::cerr << "Load failed: " << reason << '\n';
        return 2;
    }

    Mission::MissionHealth health;
    auto update = executor.start(health);
    std::cout << "Mission: " << plan.mission_id << " (" << Mission::to_string(plan.kind) << ")\n"
              << "Preflight: " << Mission::to_string(update.state) << " — " << update.reason << '\n'
              << "Validated route distance: " << route.route_distance_km << " km\n"
              << "Estimated energy (model only): " << route.estimated_energy_wh << " Wh\n";

    const Mission::Point2D simulated_positions[] = {
        {4200.0, 3500.0}, {6500.0, 4200.0}, {7900.0, 5600.0}, {1000.0, 1000.0}
    };
    for (const auto& position : simulated_positions) {
        update = executor.update(position, health);
        std::cout << "State: " << Mission::to_string(update.state)
                  << " | completed_waypoints=" << update.completed_waypoints
                  << " | " << update.reason << '\n';
    }
    std::cout << "SIMULATION ONLY: no vehicle, actuator, payload release, weapon or flight-control interface.\n";
    return update.state == Mission::MissionState::Landed ? 0 : 3;
}
