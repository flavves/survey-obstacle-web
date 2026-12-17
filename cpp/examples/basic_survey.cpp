#include <iomanip>
#include <iostream>

#include "survey_obstacle_planner/export.hpp"
#include "survey_obstacle_planner/geo.hpp"
#include "survey_obstacle_planner/planner.hpp"

int main() {
    using namespace survey_obstacle_planner;

    const GeoPoint origin{37.9512, 32.5648, std::nullopt};
    const LocalProjection proj(origin);

    MissionInput mission;
    mission.name = "konya-demo";
    mission.survey_polygon = {
        proj.to_geo({0.0, 0.0}),
        proj.to_geo({240.0, 22.0}),
        proj.to_geo({255.0, -150.0}),
        proj.to_geo({25.0, -175.0}),
        proj.to_geo({-18.0, -80.0}),
    };
    mission.obstacles = {
        PolygonObstacle{
            {
                proj.to_geo({62.0, -45.0}),
                proj.to_geo({118.0, -40.0}),
                proj.to_geo({114.0, -84.0}),
                proj.to_geo({58.0, -88.0}),
            },
            "Barn",
            false,
        },
        CircleObstacle{proj.to_geo({178.0, -96.0}), 22.0, "Tree", false},
    };
    mission.options.grid_angle = 5.0;
    mission.options.spacing = 18.0;
    mission.options.turnaround_distance = 5.0;
    mission.options.clearance = 2.0;
    mission.options.altitude = 40.0;
    mission.options.speed = 6.0;
    mission.options.home_position = proj.to_geo({-45.0, -25.0});
    mission.options.route_approach = true;
    mission.options.route_return = true;

    const OptimizationResult opt = optimize_survey(mission);
    if (!opt.ok || !opt.result.stats.has_value()) {
        std::cerr << "Planning failed: " << opt.result.error << "\n";
        return 1;
    }

    const PlanStats& s = *opt.result.stats;
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "Optimal angle: " << opt.best_angle << " deg\n";
    std::cout << "Total distance: " << s.total_distance << " m (coverage: " << s.coverage_distance << " m)\n";
    std::cout << "Waypoints: " << s.waypoint_count << " | Transects: " << s.transect_count << "\n";
    std::cout << "Estimated flight time: " << s.estimated_time_seconds << " s\n";
    std::cout << "KML size: " << export_kml(opt.result, mission).size() << " bytes\n";
    return 0;
}
