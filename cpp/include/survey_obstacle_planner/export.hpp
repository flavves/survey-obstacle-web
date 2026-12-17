#pragma once

#include <string>

#include "survey_obstacle_planner/types.hpp"

namespace survey_obstacle_planner {

/// Export a planned survey mission to KML 2.2 XML.
std::string export_kml(const PlanResult& result, const MissionInput& mission);

/// Export a planned survey mission to GeoJSON (RFC 7946) FeatureCollection.
std::string export_geojson(const PlanResult& result, const MissionInput& mission);

/// Export a planned survey mission to QGroundControl `.plan` JSON.
std::string export_qgc_plan(const PlanResult& result, const MissionInput& mission);

/// Export a planned survey mission to MAVLink `QGC WPL 110` text format.
std::string export_waypoints(const PlanResult& result, const MissionInput& mission);

}  // namespace survey_obstacle_planner
