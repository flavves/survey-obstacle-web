#pragma once

#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace survey_obstacle_planner {

// Must stay well above the integer grid in area2d.cpp (1e-5 m). Otherwise points on a border count as outside.
inline constexpr double kGeometryTolerance = 1e-4;
inline constexpr double kDefaultObstacleClearance = 2.0;
inline constexpr double kRoutingTolerance = 0.1;
inline constexpr int kCircleSides = 8;
inline constexpr int kMaxTransectCount = 1000;

enum class CoordType {
    Interior,
    InteriorHoverTrigger,
    SurveyEntry,
    SurveyExit,
    Turnaround,
};

inline std::string coord_type_to_string(CoordType type) {
    switch (type) {
        case CoordType::Interior:
            return "interior";
        case CoordType::InteriorHoverTrigger:
            return "interiorHoverTrigger";
        case CoordType::SurveyEntry:
            return "surveyEntry";
        case CoordType::SurveyExit:
            return "surveyExit";
        case CoordType::Turnaround:
            return "turnaround";
    }
    return "interior";
}

enum class EntryLocation : int {
    TopLeft = 0,
    TopRight = 1,
    BottomLeft = 2,
    BottomRight = 3,
};

struct GeoPoint {
    double lat = 0.0;
    double lon = 0.0;
    std::optional<double> alt = std::nullopt;

    bool operator==(const GeoPoint& other) const {
        return lat == other.lat && lon == other.lon && alt == other.alt;
    }
};

struct Point2D {
    double x = 0.0;
    double y = 0.0;

    Point2D operator+(const Point2D& o) const { return {x + o.x, y + o.y}; }
    Point2D operator-(const Point2D& o) const { return {x - o.x, y - o.y}; }
    Point2D operator*(double s) const { return {x * s, y * s}; }
};

struct Line2D {
    Point2D a;
    Point2D b;
};

struct Bounds2D {
    double min_x = 0.0;
    double min_y = 0.0;
    double max_x = 0.0;
    double max_y = 0.0;
    bool valid = false;
};

struct PolygonObstacle {
    std::vector<GeoPoint> vertices;
    std::string name;
    bool inclusion = false;
};

struct CircleObstacle {
    GeoPoint center;
    double radius = 0.0;
    std::string name;
    bool inclusion = false;
};

using Obstacle = std::variant<PolygonObstacle, CircleObstacle>;

inline bool obstacle_is_inclusion(const Obstacle& obs) {
    return std::visit([](const auto& o) { return o.inclusion; }, obs);
}

inline const std::string& obstacle_name(const Obstacle& obs) {
    return std::visit([](const auto& o) -> const std::string& { return o.name; }, obs);
}

struct SurveyOptions {
    double grid_angle = 0.0;
    double spacing = 20.0;
    double turnaround_distance = 0.0;
    double clearance = kDefaultObstacleClearance;
    double boundary_inset = 0.0;
    std::vector<double> vertex_offsets;
    std::optional<int> start_vertex_index = std::nullopt;
    EntryLocation entry_point = EntryLocation::TopLeft;
    bool refly_90_degrees = false;
    bool fly_alternate_transects = false;
    bool optimize_order = true;
    bool free_endpoints = false;
    bool hover_and_capture = false;
    double trigger_distance = 15.0;
    double altitude = 30.0;
    double speed = 5.0;
    std::optional<GeoPoint> home_position = std::nullopt;
    bool route_approach = false;
    bool route_return = false;
    bool auto_optimize = false;
    double min_coverage_ratio = 0.95;
};

struct MissionInput {
    std::vector<GeoPoint> survey_polygon;
    std::vector<Obstacle> obstacles;
    SurveyOptions options;
    std::string name = "survey-route";
};

struct TransectPoint {
    GeoPoint coord;
    CoordType coord_type = CoordType::Interior;
};

struct PlannedWaypoint {
    int seq = 0;
    GeoPoint coord;
    CoordType coord_type = CoordType::Interior;
    int transect_index = 0;
    double altitude = 30.0;
};

struct PlanStats {
    int transect_count = 0;
    int waypoint_count = 0;
    double total_distance = 0.0;
    double coverage_distance = 0.0;
    double transit_distance = 0.0;
    double transition_distance = 0.0;
    double raw_survey_area_sqm = 0.0;
    double survey_area_sqm = 0.0;
    double effective_area_sqm = 0.0;
    int camera_shots = 0;
    double hover_delay_seconds = 0.0;
    double estimated_time_seconds = 0.0;
    std::optional<double> unoptimized_distance = std::nullopt;
    double saved_by_2opt = 0.0;
    double saved_by_2opt_percent = 0.0;
};

struct PlanResult {
    bool ok = false;
    std::string error;
    std::string error_code;
    bool obstacle_avoidance_active = false;
    std::vector<std::vector<TransectPoint>> transects;
    std::vector<PlannedWaypoint> waypoints;
    std::vector<std::pair<GeoPoint, GeoPoint>> coverage_segments;
    std::vector<std::pair<GeoPoint, GeoPoint>> transit_segments;
    std::vector<GeoPoint> approach_points;
    std::vector<GeoPoint> departure_points;
    std::vector<std::vector<GeoPoint>> expanded_obstacle_rings;
    std::vector<std::vector<GeoPoint>> effective_survey_rings;
    std::vector<GeoPoint> adjusted_vertices;
    bool boundary_adjusted = false;
    std::optional<int> start_vertex_index = std::nullopt;
    bool auto_optimized = false;
    std::optional<double> optimal_angle = std::nullopt;
    int evaluated_candidates = 0;
    std::optional<PlanStats> stats = std::nullopt;
};

struct OptimizeOptions {
    int coarse_step = 15;
    int fine_radius = 7;
    int fine_step = 1;
    bool optimize_entry = true;
    bool clear_start_vertex = false;
    double min_coverage_ratio = 0.95;
};

struct OptimizationResult {
    bool ok = false;
    PlanResult result;
    double best_angle = 0.0;
    EntryLocation best_entry_point = EntryLocation::TopLeft;
    SurveyOptions best_options;
    std::optional<double> baseline_distance = std::nullopt;
    double improvement_meters = 0.0;
    double improvement_percent = 0.0;
    int evaluated_candidates = 0;
};

struct SimulationPoint {
    int index = 0;
    GeoPoint coord;
    std::string label;
    int seq = 0;
    CoordType coord_type = CoordType::Interior;
    std::string role;
    double cumulative_distance = 0.0;
    double arrival_time = 0.0;
    double departure_time = 0.0;
    double hold_seconds = 0.0;
};

struct SimulationLeg {
    int index = 0;
    SimulationPoint start;
    SimulationPoint end;
    double distance = 0.0;
    double bearing = 0.0;
    std::string phase;
    double start_distance = 0.0;
    double end_distance = 0.0;
    double start_time = 0.0;
    double end_time = 0.0;
};

struct SimulationTrack {
    std::vector<SimulationPoint> points;
    std::vector<SimulationLeg> legs;
    double speed = 5.0;
    double total_distance = 0.0;
    double total_time = 0.0;
};

struct SimulationSample {
    GeoPoint coord;
    double bearing = 0.0;
    std::string phase;
    bool holding = false;
    int leg_index = 0;
    SimulationLeg leg;
    double leg_progress = 0.0;
    double traveled_distance = 0.0;
    double elapsed_time = 0.0;
    double progress = 0.0;
    SimulationPoint from_point;
    SimulationPoint to_point;
};

struct CameraPreset {
    std::string id;
    std::string name;
    double sensor_width_mm = 0.0;
    double sensor_height_mm = 0.0;
    double focal_length_mm = 0.0;
    int image_width_px = 0;
    int image_height_px = 0;
};

struct CameraFootprintOptions {
    std::string preset = "mavic3e";
    double altitude = 30.0;
    std::optional<double> sensor_width_mm = std::nullopt;
    std::optional<double> sensor_height_mm = std::nullopt;
    std::optional<double> focal_length_mm = std::nullopt;
    std::optional<int> image_width_px = std::nullopt;
    std::optional<int> image_height_px = std::nullopt;
    double front_overlap = 80.0;
    double side_overlap = 70.0;
    bool landscape = true;
};

struct CameraFootprint {
    std::string preset;
    double altitude = 30.0;
    double sensor_width_mm = 0.0;
    double sensor_height_mm = 0.0;
    double focal_length_mm = 0.0;
    int image_width_px = 0;
    int image_height_px = 0;
    double front_overlap = 80.0;
    double side_overlap = 70.0;
    bool landscape = true;
    double footprint_width_m = 0.0;
    double footprint_height_m = 0.0;
    double gsd_cm_per_px = 0.0;
    double spacing = 0.0;
    double trigger_distance = 0.0;
};

struct BatteryMissionPart {
    int index = 0;
    std::string color;
    GeoPoint home_position;
    PlanResult result;
    std::vector<std::vector<TransectPoint>> transects;
    std::vector<PlannedWaypoint> waypoints;
    std::vector<std::pair<GeoPoint, GeoPoint>> coverage_segments;
    std::vector<std::pair<GeoPoint, GeoPoint>> transit_segments;
    std::vector<GeoPoint> approach_points;
    std::vector<GeoPoint> departure_points;
    double total_distance = 0.0;
    double coverage_distance = 0.0;
    double estimated_time_seconds = 0.0;
    int waypoint_count = 0;
    int transect_count = 0;
    int camera_shots = 0;
};

struct BatterySplitResult {
    bool ok = false;
    int battery_count = 0;
    double max_flight_time_sec = 900.0;
    double reserve_percent = 20.0;
    double usable_time_sec = 720.0;
    std::vector<BatteryMissionPart> missions;
};

}  // namespace survey_obstacle_planner
