#ifdef NDEBUG
#undef NDEBUG
#endif
#include "mission/mission_executor.hpp"
#include "mission/route_planner.hpp"
#include <cassert>
#include <string>

static Mission::MissionDefinition valid_plan() {
    Mission::MissionDefinition plan;
    plan.mission_id = "TEST-SAR";
    plan.kind = Mission::MissionKind::SearchAndRescue;
    plan.home = {100.0, 100.0};
    plan.approved_geofence = {{0.0, 0.0}, {5000.0, 0.0}, {5000.0, 5000.0}, {0.0, 5000.0}};
    plan.waypoints = {
        {"transit", {1000.0, 1000.0}, Mission::WaypointRole::Transit, 50.0},
        {"search", {1800.0, 1500.0}, Mission::WaypointRole::Observation, 80.0}
    };
    plan.energy_wh_per_km = 100.0;
    plan.available_energy_wh = 2000.0;
    plan.required_reserve_fraction = 0.25;
    return plan;
}

int main() {
    auto plan = valid_plan();
    const auto route = Mission::RoutePlanner::validate(plan);
    assert(route.valid);
    assert(route.route_distance_km > 0.0);

    Mission::MissionExecutor executor;
    std::string reason;
    assert(executor.load_and_validate(plan, reason));
    auto update = executor.start({});
    assert(update.state == Mission::MissionState::Enroute);
    update = executor.update({1000.0, 1000.0}, {});
    assert(update.completed_waypoints == 1U);
    assert(update.state == Mission::MissionState::Enroute);
    update = executor.update({1800.0, 1500.0}, {});
    assert(update.state == Mission::MissionState::ReturnToBase);
    update = executor.update({100.0, 100.0}, {});
    assert(update.state == Mission::MissionState::Landed);
    assert(update.mission_complete);

    Mission::MissionExecutor comms_executor;
    assert(comms_executor.load_and_validate(plan, reason));
    Mission::MissionHealth comms_lost;
    comms_lost.communications_authenticated = false;
    update = comms_executor.start(comms_lost);
    assert(update.state == Mission::MissionState::ReturnToBase);
    assert(update.reason.find("command link") != std::string::npos);

    Mission::MissionExecutor reserve_executor;
    assert(reserve_executor.load_and_validate(plan, reason));
    Mission::MissionHealth reserve_low;
    reserve_low.reserve_fraction = 0.10;
    update = reserve_executor.start(reserve_low);
    assert(update.state == Mission::MissionState::ReturnToBase);
    assert(update.reason.find("Energy reserve") != std::string::npos);

    Mission::MissionExecutor nav_executor;
    assert(nav_executor.load_and_validate(plan, reason));
    Mission::MissionHealth nav_invalid;
    nav_invalid.navigation_valid = false;
    update = nav_executor.start(nav_invalid);
    assert(update.state == Mission::MissionState::SafeHold);
    assert(update.human_review_required);

    Mission::MissionExecutor obstacle_executor;
    assert(obstacle_executor.load_and_validate(plan, reason));
    Mission::MissionHealth obstacle;
    obstacle.obstacle_clear = false;
    update = obstacle_executor.start(obstacle);
    assert(update.state == Mission::MissionState::SafeHold);

    auto outside = valid_plan();
    outside.waypoints[1].position = {6000.0, 1500.0};
    assert(!Mission::RoutePlanner::validate(outside).valid);

    auto altitude_plan = valid_plan();
    altitude_plan.minimum_altitude_m = 100.0;
    altitude_plan.maximum_altitude_m = 200.0;
    altitude_plan.home_altitude_m = 150.0;
    for (auto& waypoint : altitude_plan.waypoints) waypoint.altitude_m = 150.0;
    assert(Mission::RoutePlanner::validate(altitude_plan).valid);
    Mission::MissionExecutor altitude_executor;
    assert(altitude_executor.load_and_validate(altitude_plan, reason));
    assert(altitude_executor.start({}).state == Mission::MissionState::Enroute);
    update = altitude_executor.update_3d({1000.0, 1000.0, 201.0}, {});
    assert(update.state == Mission::MissionState::SafeHold);
    assert(update.human_review_required);
    altitude_plan.waypoints[0].altitude_m = 201.0;
    assert(!Mission::RoutePlanner::validate(altitude_plan).valid);

    auto boundary_plan = valid_plan();
    boundary_plan.boundary_warning_distance_m = 100.0;
    boundary_plan.boundary_clearance_m = 40.0;
    Mission::MissionExecutor boundary_executor;
    assert(boundary_executor.load_and_validate(boundary_plan, reason));
    assert(boundary_executor.start({}).state == Mission::MissionState::Enroute);
    update = boundary_executor.update_3d({10.0, 1500.0, 100.0}, {});
    assert(update.virtual_diversion_active);
    assert(update.virtual_diversion_waypoint.east_m > 10.0);
    update = boundary_executor.update_3d(update.virtual_diversion_waypoint, {});
    assert(!update.virtual_diversion_active);
    assert(update.reason.find("diversion reached") != std::string::npos);
    update = boundary_executor.update_3d({40.0, 1500.0, 100.0}, {});
    assert(!update.virtual_diversion_active);

    auto low_energy = valid_plan();
    low_energy.available_energy_wh = 1.0;
    assert(!Mission::RoutePlanner::validate(low_energy).valid);

    Mission::MissionExecutor geofence_executor;
    assert(geofence_executor.load_and_validate(plan, reason));
    assert(geofence_executor.start({}).state == Mission::MissionState::Enroute);
    update = geofence_executor.update({6000.0, 2000.0}, {});
    assert(update.state == Mission::MissionState::SafeHold);

    Mission::MissionExecutor abort_executor;
    assert(abort_executor.load_and_validate(plan, reason));
    assert(abort_executor.start({}).state == Mission::MissionState::Enroute);
    Mission::MissionHealth abort_request;
    abort_request.operator_abort = true;
    update = abort_executor.update({500.0, 500.0}, abort_request);
    assert(update.state == Mission::MissionState::ReturnToBase);
    return 0;
}
