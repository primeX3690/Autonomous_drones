#include "mission/mission_executor.hpp"
#include "mission/route_planner.hpp"

#include <iostream>
#include <string>

int main() {
    Mission::MissionDefinition plan;
    plan.mission_id = "NIIO-MARITIME-PATROL-SIL-01";
    plan.kind = Mission::MissionKind::MaritimePatrol;
    plan.home = {5000.0, 5000.0};
    plan.approved_geofence = {{0.0, 0.0}, {50000.0, 0.0},
                              {50000.0, 30000.0}, {0.0, 30000.0}};
    plan.waypoints = {
        {"Transit-sector-west", {12000.0, 10000.0}, Mission::WaypointRole::Transit, 250.0},
        {"Observation-sector-alpha", {24000.0, 13000.0}, Mission::WaypointRole::Observation, 300.0},
        {"Observation-sector-bravo", {30000.0, 20000.0}, Mission::WaypointRole::Observation, 300.0}
    };
    // Illustrative SIL model inputs only; not aircraft performance data.
    plan.energy_wh_per_km = 80.0;
    plan.available_energy_wh = 8000.0;
    plan.required_reserve_fraction = 0.30;

    const auto route = Mission::RoutePlanner::validate(plan);
    if (!route.valid) {
        std::cerr << "Patrol mission rejected: " << route.reason << '\n';
        return 1;
    }
    Mission::MissionExecutor executor;
    std::string reason;
    if (!executor.load_and_validate(plan, reason)) {
        std::cerr << "Patrol mission load failed: " << reason << '\n';
        return 2;
    }
    Mission::MissionHealth health;
    auto update = executor.start(health);
    std::cout << "Mission: " << plan.mission_id << " (" << Mission::to_string(plan.kind) << ")\n"
              << "Preflight state: " << Mission::to_string(update.state) << '\n'
              << "Route estimate: " << route.route_distance_km
              << " km; energy model: " << route.estimated_energy_wh << " Wh\n";
    const Mission::Point2D simulated_positions[] = {
        {12000.0, 10000.0}, {24000.0, 13000.0},
        {30000.0, 20000.0}, {5000.0, 5000.0}
    };
    for (const auto& position : simulated_positions) {
        update = executor.update(position, health);
        std::cout << "State: " << Mission::to_string(update.state)
                  << " | visited=" << update.completed_waypoints
                  << " | " << update.reason << '\n';
    }
    std::cout << "SIMULATION ONLY: no real aircraft navigation or sensor/weapon control.\n";
    return update.state == Mission::MissionState::Landed ? 0 : 3;
}
