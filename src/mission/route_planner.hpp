#ifndef MISSION_ROUTE_PLANNER_HPP
#define MISSION_ROUTE_PLANNER_HPP

#include "mission/mission_types.hpp"

namespace Mission {

class RoutePlanner {
public:
    static bool point_inside_geofence(const Point2D& point,
                                      const std::vector<Point2D>& polygon);
    static bool point_inside_geofence(const Point3D& point,
                                      const std::vector<Point2D>& polygon,
                                      double minimum_altitude_m,
                                      double maximum_altitude_m);
    static bool segment_inside_geofence(const Point2D& from,
                                        const Point2D& to,
                                        const std::vector<Point2D>& polygon);
    static double distance_to_geofence_boundary_m(
        const Point2D& point, const std::vector<Point2D>& polygon);
    static bool create_boundary_diversion(const Point2D& point,
                                          const std::vector<Point2D>& polygon,
                                          double clearance_m,
                                          Point2D& diversion_point);
    static RouteValidation validate(const MissionDefinition& mission);
    static double distance_m(const Point2D& a, const Point2D& b);
    static double distance_m(const Point3D& a, const Point3D& b);
};

} // namespace Mission
#endif
