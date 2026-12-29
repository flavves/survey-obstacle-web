#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "survey_obstacle_planner/export.hpp"
#include "survey_obstacle_planner/geo.hpp"
#include "survey_obstacle_planner/planner.hpp"

using namespace survey_obstacle_planner;

namespace {

void check(bool cond, const std::string& msg) {
    if (!cond) {
        throw std::runtime_error(msg);
    }
}

std::pair<GeoPoint, std::vector<GeoPoint>> make_square_field() {
    const GeoPoint origin{47.397742, 8.545594, std::nullopt};
    const GeoPoint p0 = origin;
    const GeoPoint p1 = geo_at_distance_and_azimuth(p0, 100.0, 90.0);
    const GeoPoint p2 = geo_at_distance_and_azimuth(p1, 100.0, 180.0);
    const GeoPoint p3 = geo_at_distance_and_azimuth(p2, 100.0, 270.0);
    return {origin, {p0, p1, p2, p3}};
}

std::vector<GeoPoint> local_rect_to_geo(
    const GeoPoint& origin, double left, double top, double width, double height) {
    const LocalProjection proj(origin);
    return {
        proj.to_geo({left, top}),
        proj.to_geo({left + width, top}),
        proj.to_geo({left + width, top + height}),
        proj.to_geo({left, top + height}),
    };
}

void assert_all_segments_clear_rect(
    const std::vector<GeoPoint>& coords,
    const GeoPoint& origin,
    double left,
    double top,
    double width,
    double height,
    double min_clearance = 1.95) {
    const LocalProjection proj(origin);
    for (size_t i = 1; i < coords.size(); ++i) {
        const Point2D a = proj.to_local(coords[i - 1]);
        const Point2D b = proj.to_local(coords[i]);
        const double dist = std::hypot(b.x - a.x, b.y - a.y);
        const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.25)));
        for (int s = 0; s <= steps; ++s) {
            const double t = static_cast<double>(s) / steps;
            const double px = a.x + (b.x - a.x) * t;
            const double py = a.y + (b.y - a.y) * t;
            const double dx = std::max({left - px, px - (left + width), 0.0});
            const double dy = std::max({top - py, py - (top + height), 0.0});
            const double clearance = std::hypot(dx, dy);
            if (clearance < min_clearance) {
                std::ostringstream os;
                os << "Segment " << (i - 1) << "->" << i << " entered rect clearance: " << clearance
                   << " m at (" << px << ", " << py << ")";
                throw std::runtime_error(os.str());
            }
        }
    }
}

void assert_all_segments_clear_circle(
    const std::vector<GeoPoint>& coords,
    const GeoPoint& center,
    double radius,
    double min_clearance = 1.95) {
    for (size_t i = 1; i < coords.size(); ++i) {
        const GeoPoint& a = coords[i - 1];
        const GeoPoint& b = coords[i];
        const double dist = geo_distance(a, b);
        const double az = geo_azimuth(a, b);
        const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.25)));
        for (int s = 0; s <= steps; ++s) {
            const GeoPoint pt = (s == 0) ? a
                                         : ((s == steps) ? b
                                                         : geo_at_distance_and_azimuth(
                                                               a, dist * static_cast<double>(s) / steps, az));
            const double d = geo_distance(pt, center);
            if (d < radius + min_clearance) {
                std::ostringstream os;
                os << "Segment " << (i - 1) << "->" << i << " entered circle clearance: d=" << d
                   << " m < " << (radius + min_clearance) << " m";
                throw std::runtime_error(os.str());
            }
        }
    }
}

std::vector<GeoPoint> wp_coords(const PlanResult& res) {
    std::vector<GeoPoint> out;
    out.reserve(res.waypoints.size());
    for (const auto& w : res.waypoints) {
        out.push_back(w.coord);
    }
    return out;
}

void test_polygon_obstacle_clearance() {
    const auto [origin, poly] = make_square_field();
    const Obstacle obs = PolygonObstacle{local_rect_to_geo(origin, 35, -65, 30, 30), "Box", false};
    SurveyOptions opts;
    opts.grid_angle = 0.0;
    opts.spacing = 15.0;
    opts.clearance = 2.0;

    const PlanResult res = plan_survey(poly, {obs}, opts);
    check(res.ok, "plan_survey failed: " + res.error);
    check(res.obstacle_avoidance_active, "expected obstacle_avoidance_active");
    check(res.waypoints.size() > 6, "expected detour waypoints");
    assert_all_segments_clear_rect(wp_coords(res), origin, 35, -65, 30, 30, 1.95);
}

void test_circular_obstacle_rotated_grid() {
    const auto [origin, poly] = make_square_field();
    const LocalProjection proj(origin);
    const GeoPoint center = proj.to_geo({50.0, -50.0});
    const Obstacle obs = CircleObstacle{center, 15.0, "Tower", false};

    for (const double angle : {0.0, 30.0, 45.0, 90.0, 135.0}) {
        SurveyOptions opts;
        opts.grid_angle = angle;
        opts.spacing = 18.0;
        opts.turnaround_distance = 10.0;
        opts.refly_90_degrees = (angle == 45.0);
        const PlanResult res = plan_survey(poly, {obs}, opts);
        check(res.ok, "circle failed at angle=" + std::to_string(angle) + ": " + res.error);
        check(res.obstacle_avoidance_active, "expected obstacle avoidance active");
        assert_all_segments_clear_circle(wp_coords(res), center, 15.0, 1.95);
    }
}

void test_long_barrier_2opt_parity() {
    const auto [origin, poly] = make_square_field();
    const Obstacle obs = PolygonObstacle{local_rect_to_geo(origin, 10, -60, 80, 20), "Barrier", false};

    for (const EntryLocation entry :
         {EntryLocation::TopLeft, EntryLocation::TopRight, EntryLocation::BottomLeft, EntryLocation::BottomRight}) {
        SurveyOptions opts;
        opts.grid_angle = 0.0;
        opts.spacing = 10.0;
        opts.turnaround_distance = 0.0;
        opts.entry_point = entry;
        opts.optimize_order = true;

        const PlanResult res = plan_survey(poly, {obs}, opts);
        check(res.ok && res.stats.has_value(), "long barrier failed: " + res.error);
        assert_all_segments_clear_rect(wp_coords(res), origin, 10, -60, 80, 20, 1.95);
        check(res.stats->total_distance < 1105.0,
              "expected < 1105 m after 2-opt, got " + std::to_string(res.stats->total_distance));
        check(res.stats->saved_by_2opt > 250.0,
              "expected > 250 m saved by 2-opt, got " + std::to_string(res.stats->saved_by_2opt));
        check(std::abs(res.stats->coverage_distance - 806.4) < 5.0,
              "expected coverage ~806.4 m, got " + std::to_string(res.stats->coverage_distance));
    }
}

void test_blocked_area_returns_no_safe_path() {
    const auto [origin, poly] = make_square_field();
    const Obstacle blocker = PolygonObstacle{local_rect_to_geo(origin, -10, -60, 120, 20), "Wall", false};
    SurveyOptions opts;
    opts.spacing = 20.0;
    const PlanResult res = plan_survey(poly, {blocker}, opts);
    check(!res.ok, "expected failure when field is split in two");
    check(res.error_code == "noSafePath", "expected noSafePath, got " + res.error_code);
}

void test_home_transitions_and_simulation_parity() {
    const GeoPoint origin{37.9512, 32.5648, std::nullopt};
    const LocalProjection proj(origin);
    const std::vector<GeoPoint> poly = {
        proj.to_geo({0, 0}),     proj.to_geo({240, 22}), proj.to_geo({255, -150}),
        proj.to_geo({25, -175}), proj.to_geo({-18, -80}),
    };
    const std::vector<Obstacle> obstacles = {
        PolygonObstacle{
            {proj.to_geo({62, -45}), proj.to_geo({118, -40}), proj.to_geo({114, -84}), proj.to_geo({58, -88})},
            "Barn",
            false,
        },
        CircleObstacle{proj.to_geo({178, -96}), 22.0, "Tree", false},
    };
    const GeoPoint home = proj.to_geo({-45.0, -25.0});

    for (const bool hover : {false, true}) {
        for (const double angle : {5.0, 45.0, 87.0}) {
            SurveyOptions opts;
            opts.grid_angle = angle;
            opts.spacing = 18.0;
            opts.turnaround_distance = 5.0;
            opts.clearance = 2.0;
            opts.speed = 6.0;
            opts.hover_and_capture = hover;
            opts.trigger_distance = 25.0;
            opts.home_position = home;
            opts.route_approach = true;
            opts.route_return = true;

            const PlanResult res = plan_survey(poly, obstacles, opts);
            check(res.ok && res.stats.has_value(), "Konya plan failed: " + res.error);
            const auto sim = build_simulation_track(res, opts);
            check(sim.has_value(), "simulation track missing");
            check(std::abs(res.stats->total_distance - sim->total_distance) < 1e-4,
                  "distance mismatch between plan_survey and simulation track");
            check(std::abs(res.stats->estimated_time_seconds - sim->total_time) < 1e-4,
                  "time mismatch between plan_survey and simulation track");
            check(std::abs(res.stats->total_distance - (res.stats->coverage_distance + res.stats->transit_distance)) <
                      1e-4,
                  "total_distance != coverage + transit");
        }
    }
}

void test_optimize_survey_konya_parity() {
    const GeoPoint origin{37.9512, 32.5648, std::nullopt};
    const LocalProjection proj(origin);
    const std::vector<GeoPoint> poly = {
        proj.to_geo({0, 0}),     proj.to_geo({240, 22}), proj.to_geo({255, -150}),
        proj.to_geo({25, -175}), proj.to_geo({-18, -80}),
    };
    const GeoPoint tree_center = proj.to_geo({178.0, -96.0});
    const std::vector<Obstacle> obstacles = {
        PolygonObstacle{
            {proj.to_geo({62, -45}), proj.to_geo({118, -40}), proj.to_geo({114, -84}), proj.to_geo({58, -88})},
            "Barn",
            false,
        },
        CircleObstacle{tree_center, 22.0, "Tree", false},
    };
    SurveyOptions opts;
    opts.grid_angle = 5.0;
    opts.spacing = 18.0;
    opts.turnaround_distance = 5.0;
    opts.clearance = 2.0;
    opts.home_position = proj.to_geo({-45.0, -25.0});
    opts.route_approach = true;
    opts.route_return = true;

    const OptimizationResult opt = optimize_survey(poly, obstacles, opts);
    check(opt.ok && opt.result.stats.has_value(), "optimize_survey failed");
    check(opt.result.auto_optimized, "expected auto_optimized=true");
    check(opt.best_angle == 87.0, "expected best_angle == 87.0, got " + std::to_string(opt.best_angle));
    check(opt.improvement_meters > 200.0, "expected > 200 m improvement");
    check(std::abs(opt.result.stats->total_distance - 3025.86) < 2.0,
          "expected optimal distance ~3025.86 m, got " + std::to_string(opt.result.stats->total_distance));
    assert_all_segments_clear_circle(wp_coords(opt.result), tree_center, 22.0, 1.95);
}

void test_coverage_completeness_guard() {
    const LocalProjection proj(GeoPoint{47.397742, 8.545594, std::nullopt});
    const std::vector<GeoPoint> rect = {
        proj.to_geo({0, 0}), proj.to_geo({60, 0}), proj.to_geo({60, -100}), proj.to_geo({0, -100})};
    SurveyOptions opts;
    opts.grid_angle = 0.0;
    opts.spacing = 35.0;
    opts.clearance = 2.0;

    OptimizeOptions unguarded_opts;
    unguarded_opts.min_coverage_ratio = 0.0;
    const OptimizationResult unguarded = optimize_survey(rect, {}, opts, unguarded_opts);

    OptimizeOptions guarded_opts;
    guarded_opts.min_coverage_ratio = 0.95;
    const OptimizationResult guarded = optimize_survey(rect, {}, opts, guarded_opts);

    check(unguarded.ok && guarded.ok && unguarded.result.stats.has_value() && guarded.result.stats.has_value(),
          "coverage guard optimization failed");
    const double expected_cov = guarded.result.stats->effective_area_sqm / opts.spacing;
    check(unguarded.result.stats->coverage_distance < expected_cov * 0.85,
          "expected unguarded optimizer to pick under-covered shortcut");
    check(guarded.result.stats->coverage_distance >= expected_cov * 0.95 - 1e-3,
          "expected guarded optimizer to preserve >=95% coverage");
}

void test_boundary_inset_per_vertex_and_start_corner() {
    const auto [origin, poly] = make_square_field();
    const LocalProjection proj(origin);

    SurveyOptions uniform_opts;
    uniform_opts.spacing = 15.0;
    uniform_opts.boundary_inset = 10.0;
    const PlanResult shrunk = plan_survey(poly, {}, uniform_opts);
    check(shrunk.ok && shrunk.stats.has_value(), "uniform inset failed");
    check(std::abs(shrunk.stats->survey_area_sqm - 6400.0) < 35.0,
          "expected ~6400 sqm after 10 m inset, got " + std::to_string(shrunk.stats->survey_area_sqm));

    SurveyOptions collapsed_opts;
    collapsed_opts.boundary_inset = 60.0;
    const PlanResult collapsed = plan_survey(poly, {}, collapsed_opts);
    check(!collapsed.ok && collapsed.error_code == "insetCollapsed", "expected insetCollapsed");

    // Per-vertex shrink + CW/CCW parity
    SurveyOptions v_opts;
    v_opts.spacing = 15.0;
    v_opts.boundary_inset = 5.0;
    v_opts.vertex_offsets = {15.0, 0.0, 0.0, 0.0};
    const PlanResult pv = plan_survey(poly, {}, v_opts);
    check(pv.ok && pv.stats.has_value(), "per-vertex shrink failed");

    std::vector<GeoPoint> rev_poly(poly.rbegin(), poly.rend());
    SurveyOptions rev_opts;
    rev_opts.spacing = 15.0;
    rev_opts.boundary_inset = 5.0;
    rev_opts.vertex_offsets = {0.0, 0.0, 0.0, 15.0};
    const PlanResult pv_rev = plan_survey(rev_poly, {}, rev_opts);
    check(pv_rev.ok && pv_rev.stats.has_value(), "reversed per-vertex shrink failed");
    check(std::abs(pv.stats->survey_area_sqm - pv_rev.stats->survey_area_sqm) < 5.0, "CW/CCW area mismatch");

    // Bowtie protection on over-shrunk corner
    SurveyOptions bowtie_opts;
    bowtie_opts.spacing = 15.0;
    bowtie_opts.vertex_offsets = {120.0, 0.0, 0.0, 0.0};
    const PlanResult bowtie = plan_survey(poly, {}, bowtie_opts);
    if (bowtie.ok) {
        for (const auto& wp : bowtie.waypoints) {
            const Point2D lp = proj.to_local(wp.coord);
            check(lp.x >= -0.5 && lp.x <= 101.0 && lp.y >= -101.0 && lp.y <= 0.5, "bowtie waypoint escaped field");
        }
    }

    // Start vertex pinning
    for (int idx = 0; idx < 4; ++idx) {
        SurveyOptions sv_opts;
        sv_opts.spacing = 15.0;
        sv_opts.start_vertex_index = idx;
        const PlanResult sv = plan_survey(poly, {}, sv_opts);
        check(sv.ok && sv.start_vertex_index == idx, "start_vertex_index failed");
        const double d_clicked = geo_distance(sv.waypoints.front().coord, poly[static_cast<size_t>(idx)]);
        for (int other = 0; other < 4; ++other) {
            if (other != idx) {
                check(d_clicked < geo_distance(sv.waypoints.front().coord, poly[static_cast<size_t>(other)]),
                      "first waypoint not closest to pinned corner");
            }
        }
    }
}

void test_camera_battery_and_exporters() {
    CameraFootprintOptions cam_opts;
    cam_opts.preset = "mavic3e";
    cam_opts.altitude = 60.0;
    cam_opts.front_overlap = 80.0;
    cam_opts.side_overlap = 70.0;
    const CameraFootprint fp = compute_camera_footprint(cam_opts);
    check(fp.gsd_cm_per_px > 1.5 && fp.gsd_cm_per_px < 1.7, "unexpected M3E GSD");
    check(fp.spacing > 24.0 && fp.spacing < 27.0, "unexpected M3E spacing");

    const GeoPoint origin{37.8715, 32.4846, std::nullopt};
    const LocalProjection proj(origin);
    MissionInput mission;
    mission.name = "cpp-export-test";
    mission.survey_polygon = {
        proj.to_geo({0, 0}), proj.to_geo({250, 12}), proj.to_geo({265, -175}), proj.to_geo({10, -190})};
    const GeoPoint circle_center = proj.to_geo({130.0, -95.0});
    mission.obstacles = {CircleObstacle{circle_center, 22.0, "Tower", false}};
    mission.options.spacing = 15.0;
    mission.options.speed = 6.0;
    mission.options.altitude = 40.0;
    mission.options.home_position = proj.to_geo({-35.0, -25.0});
    mission.options.route_approach = true;
    mission.options.route_return = true;

    const PlanResult res = plan_survey(mission);
    check(res.ok && res.stats.has_value(), "battery test plan failed");

    const BatterySplitResult split = split_mission_by_battery(
        res, mission.survey_polygon, mission.obstacles, mission.options, 180.0, 20.0);
    check(split.ok && split.battery_count >= 3, "expected >= 3 batteries");
    int total_transects = 0;
    for (const auto& part : split.missions) {
        total_transects += part.transect_count;
        assert_all_segments_clear_circle(wp_coords(part.result), circle_center, 22.0, 1.9);
    }
    check(total_transects == res.stats->transect_count, "transect count lost during battery split");

    // Exporters
    const std::string kml = export_kml(res, mission);
    const std::string geojson = export_geojson(res, mission);
    const std::string qgc = export_qgc_plan(res, mission);
    const std::string wpl = export_waypoints(res, mission);
    check(kml.find("<kml") != std::string::npos && kml.find("Flight Path") != std::string::npos, "invalid KML");
    check(geojson.find("\"FeatureCollection\"") != std::string::npos, "invalid GeoJSON");
    check(qgc.find("\"fileType\": \"Plan\"") != std::string::npos, "invalid QGC .plan");
    check(wpl.rfind("QGC WPL 110\n", 0) == 0, "invalid MAVLink WPL 110");
}

void test_obstacle_in_the_notch_of_a_concave_field() {
    const LocalProjection proj(GeoPoint{39.0, 35.0});
    std::vector<GeoPoint> polygon;
    for (const Point2D p : std::vector<Point2D>{
             {0, 0}, {200, 0}, {200, 150}, {140, 150}, {140, 50}, {60, 50}, {60, 150}, {0, 150}}) {
        polygon.push_back(proj.to_geo(p));
    }
    CircleObstacle circle;
    circle.center = proj.to_geo({100.0, 100.0});
    circle.radius = 15.0;
    for (const double angle : {90.0, 60.0}) {
        SurveyOptions options;
        options.grid_angle = angle;
        options.spacing = 20.0;
        const PlanResult res = plan_survey(polygon, {circle}, options);
        check(res.ok && res.obstacle_avoidance_active, "obstacle in the notch ignored");
        assert_all_segments_clear_circle(wp_coords(res), circle.center, 15.0);
    }
}

void test_battery_legs_keep_clear_or_the_split_fails() {
    const LocalProjection proj(GeoPoint{39.0, 35.0});
    const std::vector<GeoPoint> polygon = {
        proj.to_geo({0.0, 0.0}), proj.to_geo({300.0, 0.0}), proj.to_geo({300.0, 300.0}), proj.to_geo({0.0, 300.0})};
    CircleObstacle circle;
    circle.center = proj.to_geo({150.0, 150.0});
    circle.radius = 40.0;
    const GeoPoint home = proj.to_geo({-20.0, -20.0});
    for (const double angle : {10.0, 30.0}) {
        SurveyOptions options;
        options.grid_angle = angle;
        options.spacing = 20.0;
        options.speed = 5.0;
        options.home_position = home;
        options.route_approach = true;
        options.route_return = true;
        const PlanResult res = plan_survey(polygon, {circle}, options);
        for (int minutes = 5; minutes <= 25; ++minutes) {
            const auto split = split_mission_by_battery(res, polygon, {circle}, options, minutes * 60.0, 20.0);
            check(split.ok, "battery split failed");
            for (const auto& part : split.missions) {
                std::vector<GeoPoint> path = {home};
                for (const auto& w : part.waypoints) {
                    path.push_back(w.coord);
                }
                path.push_back(home);
                assert_all_segments_clear_circle(path, circle.center, 40.0, 1.8);
            }
        }
    }
    SurveyOptions blocked;
    blocked.spacing = 20.0;
    blocked.home_position = circle.center;
    const PlanResult res = plan_survey(polygon, {circle}, blocked);
    const auto split = split_mission_by_battery(res, polygon, {circle}, blocked, 900.0, 20.0);
    check(res.ok && !split.ok && split.missions.empty(), "split must fail without a safe path to Home");
}

// Route lengths recorded from planner.js. PARITY_CASES is set by CMake.
void test_shared_cases_match_the_javascript_version() {
    std::ifstream file(PARITY_CASES);
    check(file.good(), std::string("cannot read ") + PARITY_CASES);
    int count = 0;
    for (std::string line; std::getline(file, line);) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        ++count;
        std::istringstream in(line);
        const auto point = [&in] {
            GeoPoint p;
            in >> p.lat >> p.lon;
            return p;
        };
        const auto ring = [&in, &point] {
            size_t size = 0;
            in >> size;
            std::vector<GeoPoint> points(size);
            std::generate(points.begin(), points.end(), point);
            return points;
        };
        std::string mode;
        SurveyOptions options;
        in >> mode >> options.spacing >> options.clearance >> options.turnaround_distance >> options.grid_angle;
        const GeoPoint home = point();
        double expected = 0.0;
        in >> expected;
        options.free_endpoints = mode != "default";
        if (mode == "free-home") {
            options.home_position = home;
            options.route_approach = true;
            options.route_return = true;
        }
        if (mode == "free-pinned") {
            options.start_vertex_index = 0;
        }
        const std::vector<GeoPoint> polygon = ring();
        std::vector<Obstacle> obstacles;
        size_t size = 0;
        in >> size;
        for (size_t i = 0; i < size; ++i) {
            std::string kind;
            in >> kind;
            if (kind == "C") {
                CircleObstacle circle;
                circle.center = point();
                in >> circle.radius;
                obstacles.emplace_back(circle);
            } else {
                PolygonObstacle area;
                area.vertices = ring();
                obstacles.emplace_back(area);
            }
        }
        check(static_cast<bool>(in), "incomplete case");
        const auto result = plan_survey(polygon, obstacles, options);
        check(result.ok == (expected > 0.0), mode + ": " + result.error);
        if (result.ok) {
            check(std::abs(result.stats->total_distance - expected) < 0.5,
                  mode + ": " + std::to_string(result.stats->total_distance) + " instead of " + std::to_string(expected));
        }
    }
    check(count == 24, "expected 24 cases");
}

}  // namespace

int main() {
    const std::vector<std::pair<std::string, std::function<void()>>> tests = {
        {"polygon_obstacle_clearance", test_polygon_obstacle_clearance},
        {"circular_obstacle_rotated_grid", test_circular_obstacle_rotated_grid},
        {"long_barrier_2opt_parity", test_long_barrier_2opt_parity},
        {"blocked_area_returns_no_safe_path", test_blocked_area_returns_no_safe_path},
        {"home_transitions_and_simulation_parity", test_home_transitions_and_simulation_parity},
        {"optimize_survey_konya_parity", test_optimize_survey_konya_parity},
        {"coverage_completeness_guard", test_coverage_completeness_guard},
        {"boundary_inset_per_vertex_and_start_corner", test_boundary_inset_per_vertex_and_start_corner},
        {"camera_battery_and_exporters", test_camera_battery_and_exporters},
        {"obstacle_in_the_notch_of_a_concave_field", test_obstacle_in_the_notch_of_a_concave_field},
        {"battery_legs_keep_clear_or_the_split_fails", test_battery_legs_keep_clear_or_the_split_fails},
        {"shared_cases_match_the_javascript_version", test_shared_cases_match_the_javascript_version},
    };

    int passed = 0;
    for (const auto& [name, fn] : tests) {
        try {
            fn();
            std::cout << "[PASS] " << name << "\n";
            ++passed;
        } catch (const std::exception& ex) {
            std::cerr << "[FAIL] " << name << ": " << ex.what() << "\n";
            return 1;
        }
    }
    std::cout << "All " << passed << "/" << tests.size() << " C++20 tests passed.\n";
    return 0;
}
