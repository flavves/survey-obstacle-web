// Ökmen Algorithm by Batuhan Ökmen. See ALGORITHM.md in the repository.
// Base grid generation is ported from QGroundControl's SurveyComplexItem.
#pragma once

#include <optional>
#include <vector>

#include "survey_obstacle_planner/area2d.hpp"
#include "survey_obstacle_planner/types.hpp"

namespace survey_obstacle_planner {

struct CoverageSegment {
    Line2D coverage;
    Line2D flight;
};

/// Clip survey lines against a 2D area with holes and compute shortest collision-free paths.
class SurveyPathPlanner {
public:
    explicit SurveyPathPlanner(const Area2D& area);

    /// Clip a 2D segment against the traversable area.
    std::vector<Line2D> clip(const Line2D& line) const;

    /// Shortest collision-free polyline between `start` and `end` (empty if unreachable).
    std::vector<Point2D> shortest_path(const Point2D& start, const Point2D& end);

    /// Points outside the route whose straight distance counts when the ends are free, such as Home.
    struct FreeEnds {
        std::optional<Point2D> from = std::nullopt;
        std::optional<Point2D> to = std::nullopt;
    };

    /// Bounded 2-Opt reordering of clipped coverage segments minimizing inter-segment detour transit.
    /// With `free_ends` the route may start and end at any segment.
    std::vector<CoverageSegment> optimize_order(
        const std::vector<CoverageSegment>& segments,
        const std::optional<FreeEnds>& free_ends = std::nullopt);

private:
    bool has_vertex(const Point2D& point) const;
    bool contains(const Point2D& point) const;
    bool is_clear(const Line2D& line) const;
    void build_graph();

    Area2D area_;
    std::vector<Line2D> edges_;
    std::vector<Point2D> vertices_;
    std::vector<std::vector<std::pair<int, double>>> graph_;
    bool graph_built_ = false;
};

/// Plan an obstacle-avoiding UAV survey mission.
PlanResult plan_survey(
    const std::vector<GeoPoint>& survey_polygon,
    const std::vector<Obstacle>& obstacles = {},
    const SurveyOptions& options = {});

PlanResult plan_survey(const MissionInput& mission);

/// Automatically search grid angles (and entry corner if unpinned) for the shortest valid route
/// subject to the `min_coverage_ratio` coverage completeness guard.
OptimizationResult optimize_survey(
    const std::vector<GeoPoint>& survey_polygon,
    const std::vector<Obstacle>& obstacles = {},
    const SurveyOptions& options = {},
    const OptimizeOptions& opt_options = {});

OptimizationResult optimize_survey(
    const MissionInput& mission,
    const OptimizeOptions& opt_options = {});

/// Return built-in photogrammetry camera presets.
const std::vector<CameraPreset>& camera_presets();

/// Compute ground footprint, GSD, transect spacing, and trigger distance from camera + overlap settings.
CameraFootprint compute_camera_footprint(const CameraFootprintOptions& options = {});

/// Split a planned mission into multiple battery flights with obstacle-avoiding swap legs.
BatterySplitResult split_mission_by_battery(
    const PlanResult& result,
    const std::vector<GeoPoint>& survey_polygon = {},
    const std::vector<Obstacle>& obstacles = {},
    const SurveyOptions& options = {},
    double max_flight_time_sec = 900.0,
    double reserve_percent = 20.0);

/// Build a time-parameterized simulation track matching `PlanStats::total_distance` & `estimated_time_seconds`.
std::optional<SimulationTrack> build_simulation_track(
    const PlanResult& result,
    const SurveyOptions& options = {});

/// Sample instantaneous vehicle pose and mission phase along a SimulationTrack.
std::optional<SimulationSample> sample_simulation_track(
    const SimulationTrack& track,
    double elapsed_seconds);

}  // namespace survey_obstacle_planner
