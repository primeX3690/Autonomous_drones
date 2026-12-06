#include "mission/route_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace Mission {
namespace {
bool finite_point(const Point2D& p) {
    return std::isfinite(p.east_m) && std::isfinite(p.north_m);
}
bool finite_point(const Point3D& p) {
    return finite_point(Point2D{p.east_m, p.north_m}) && std::isfinite(p.altitude_m);
}
}

double RoutePlanner::distance_m(const Point2D& a, const Point2D& b) {
    return std::hypot(a.east_m - b.east_m, a.north_m - b.north_m);
}

double RoutePlanner::distance_m(const Point3D& a, const Point3D& b) {
    return std::hypot(distance_m(Point2D{a.east_m, a.north_m},
                                 Point2D{b.east_m, b.north_m}),
                      a.altitude_m - b.altitude_m);
}

bool RoutePlanner::point_inside_geofence(const Point2D& point,
                                         const std::vector<Point2D>& polygon) {
    if (!finite_point(point) || polygon.size() < 3U) return false;
    bool inside = false;
    constexpr double epsilon = 1e-9;
    for (std::size_t i = 0, j = polygon.size() - 1U; i < polygon.size(); j = i++) {
        const auto& a = polygon[j];
        const auto& b = polygon[i];
        if (!finite_point(a) || !finite_point(b)) return false;
        const double cross = (point.east_m - a.east_m) * (b.north_m - a.north_m) -
                             (point.north_m - a.north_m) * (b.east_m - a.east_m);
        const double dot = (point.east_m - a.east_m) * (point.east_m - b.east_m) +
                           (point.north_m - a.north_m) * (point.north_m - b.north_m);
        if (std::abs(cross) <= epsilon && dot <= epsilon) return true;
        const bool intersects = ((b.north_m > point.north_m) != (a.north_m > point.north_m)) &&
            (point.east_m < (a.east_m - b.east_m) * (point.north_m - b.north_m) /
                            (a.north_m - b.north_m) + b.east_m);
        if (intersects) inside = !inside;
    }
    return inside;
}

bool RoutePlanner::point_inside_geofence(const Point3D& point,
                                         const std::vector<Point2D>& polygon,
                                         double minimum_altitude,
                                         double maximum_altitude) {
    return finite_point(point) && std::isfinite(minimum_altitude) &&
           std::isfinite(maximum_altitude) && minimum_altitude <= maximum_altitude &&
           point.altitude_m >= minimum_altitude && point.altitude_m <= maximum_altitude &&
           point_inside_geofence(Point2D{point.east_m, point.north_m}, polygon);
}

double RoutePlanner::distance_to_geofence_boundary_m(
    const Point2D& point, const std::vector<Point2D>& polygon) {
    if (!finite_point(point) || polygon.size() < 3U) {
        return std::numeric_limits<double>::infinity();
    }
    double minimum_distance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0U; i < polygon.size(); ++i) {
        const auto& start = polygon[i];
        const auto& end = polygon[(i + 1U) % polygon.size()];
        if (!finite_point(start) || !finite_point(end)) {
            return std::numeric_limits<double>::infinity();
        }
        const double dx = end.east_m - start.east_m;
        const double dy = end.north_m - start.north_m;
        const double length_squared = dx * dx + dy * dy;
        if (length_squared <= 1e-18) continue;
        const double projection = std::clamp(
            ((point.east_m - start.east_m) * dx +
             (point.north_m - start.north_m) * dy) / length_squared,
            0.0, 1.0);
        const Point2D closest{start.east_m + projection * dx,
                              start.north_m + projection * dy};
        minimum_distance = std::min(minimum_distance, distance_m(point, closest));
    }
    return minimum_distance;
}

bool RoutePlanner::create_boundary_diversion(const Point2D& point,
                                             const std::vector<Point2D>& polygon,
                                             double clearance,
                                             Point2D& diversion_point) {
    diversion_point = {};
    if (!finite_point(point) || !std::isfinite(clearance) || clearance <= 0.0 ||
        polygon.size() < 3U || !point_inside_geofence(point, polygon)) {
        return false;
    }
    double twice_signed_area = 0.0;
    for (std::size_t i = 0U; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto& b = polygon[(i + 1U) % polygon.size()];
        if (!finite_point(a) || !finite_point(b)) return false;
        twice_signed_area += a.east_m * b.north_m - b.east_m * a.north_m;
    }
    if (!std::isfinite(twice_signed_area) || std::abs(twice_signed_area) <= 1e-9) {
        return false;
    }

    double nearest_distance_squared = std::numeric_limits<double>::infinity();
    Point2D nearest_point{};
    Point2D inward_normal{};
    for (std::size_t i = 0U; i < polygon.size(); ++i) {
        const auto& start = polygon[i];
        const auto& end = polygon[(i + 1U) % polygon.size()];
        const double dx = end.east_m - start.east_m;
        const double dy = end.north_m - start.north_m;
        const double length_squared = dx * dx + dy * dy;
        if (length_squared <= 1e-18) continue;
        const double projection = std::clamp(
            ((point.east_m - start.east_m) * dx +
             (point.north_m - start.north_m) * dy) / length_squared,
            0.0, 1.0);
        const Point2D closest{start.east_m + projection * dx,
                              start.north_m + projection * dy};
        const double offset_x = point.east_m - closest.east_m;
        const double offset_y = point.north_m - closest.north_m;
        const double distance_squared = offset_x * offset_x + offset_y * offset_y;
        if (distance_squared < nearest_distance_squared) {
            const double length = std::sqrt(length_squared);
            const double orientation = twice_signed_area > 0.0 ? 1.0 : -1.0;
            nearest_distance_squared = distance_squared;
            nearest_point = closest;
            inward_normal = {-orientation * dy / length, orientation * dx / length};
        }
    }
    if (!std::isfinite(nearest_distance_squared)) return false;
    const Point2D candidate{nearest_point.east_m + inward_normal.east_m * clearance,
                            nearest_point.north_m + inward_normal.north_m * clearance};
    if (!point_inside_geofence(candidate, polygon)) return false;
    diversion_point = candidate;
    return true;
}

bool RoutePlanner::segment_inside_geofence(const Point2D& from, const Point2D& to,
                                           const std::vector<Point2D>& polygon) {
    if (!point_inside_geofence(from, polygon) || !point_inside_geofence(to, polygon)) return false;
    const double length = distance_m(from, to);
    if (!std::isfinite(length)) return false;
    const auto samples = static_cast<std::size_t>(std::max(1.0, std::ceil(length / 25.0)));
    for (std::size_t i = 1; i < samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        Point2D p{from.east_m + (to.east_m - from.east_m) * t,
                  from.north_m + (to.north_m - from.north_m) * t};
        if (!point_inside_geofence(p, polygon)) return false;
    }
    return true;
}

RouteValidation RoutePlanner::validate(const MissionDefinition& mission) {
    RouteValidation result;
    if (mission.mission_id.empty()) {
        result.reason = "Mission ID is required";
        return result;
    }
    if (mission.approved_geofence.size() < 3U || mission.waypoints.empty()) {
        result.reason = "A polygon geofence and at least one waypoint are required";
        return result;
    }
    if (!std::isfinite(mission.minimum_altitude_m) ||
        !std::isfinite(mission.maximum_altitude_m) ||
        mission.minimum_altitude_m >= mission.maximum_altitude_m ||
        !std::isfinite(mission.boundary_warning_distance_m) ||
        mission.boundary_warning_distance_m <= 0.0 ||
        !std::isfinite(mission.boundary_clearance_m) ||
        mission.boundary_clearance_m <= 0.0 ||
        mission.boundary_clearance_m >= mission.boundary_warning_distance_m) {
        result.reason = "Altitude limits or boundary-diversion distances are invalid";
        return result;
    }
    if (!std::isfinite(mission.energy_wh_per_km) || mission.energy_wh_per_km <= 0.0 ||
        !std::isfinite(mission.available_energy_wh) || mission.available_energy_wh <= 0.0 ||
        !std::isfinite(mission.required_reserve_fraction) ||
        mission.required_reserve_fraction < 0.0 || mission.required_reserve_fraction >= 1.0) {
        result.reason = "Energy model or reserve fraction is invalid";
        return result;
    }
    if (!point_inside_geofence(Point3D{mission.home.east_m, mission.home.north_m,
                                       mission.home_altitude_m},
                               mission.approved_geofence, mission.minimum_altitude_m,
                               mission.maximum_altitude_m)) {
        result.reason = "Home point lies outside the approved 3-D geofence";
        return result;
    }

    Point2D previous = mission.home;
    double previous_altitude = mission.home_altitude_m;
    double total_distance_m = 0.0;
    for (const auto& waypoint : mission.waypoints) {
        if (waypoint.name.empty() || !std::isfinite(waypoint.acceptance_radius_m) ||
            waypoint.acceptance_radius_m <= 0.0 || !std::isfinite(waypoint.altitude_m) ||
            waypoint.altitude_m < mission.minimum_altitude_m ||
            waypoint.altitude_m > mission.maximum_altitude_m) {
            result.reason = "Waypoint metadata or acceptance radius is invalid";
            return result;
        }
        if (!segment_inside_geofence(previous, waypoint.position, mission.approved_geofence)) {
            result.reason = "A route segment leaves the approved geofence";
            return result;
        }
        total_distance_m += distance_m(
            Point3D{previous.east_m, previous.north_m, previous_altitude},
            Point3D{waypoint.position.east_m, waypoint.position.north_m,
                    waypoint.altitude_m});
        previous = waypoint.position;
        previous_altitude = waypoint.altitude_m;
    }
    if (!segment_inside_geofence(previous, mission.home, mission.approved_geofence)) {
        result.reason = "Return-to-home segment leaves the approved geofence";
        return result;
    }
    total_distance_m += distance_m(
        Point3D{previous.east_m, previous.north_m, previous_altitude},
        Point3D{mission.home.east_m, mission.home.north_m, mission.home_altitude_m});
    result.route_distance_km = total_distance_m / 1000.0;
    result.estimated_energy_wh = result.route_distance_km * mission.energy_wh_per_km;
    const double energy_with_reserve = result.estimated_energy_wh /
        (1.0 - mission.required_reserve_fraction);
    if (!std::isfinite(energy_with_reserve) || energy_with_reserve > mission.available_energy_wh) {
        result.reason = "Available energy does not cover the planned route plus required reserve";
        return result;
    }
    result.valid = true;
    result.reason = "Route and energy budget passed software preflight checks";
    return result;
}

} // namespace Mission
