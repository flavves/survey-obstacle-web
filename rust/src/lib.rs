#![forbid(unsafe_code)]

//! # survey-obstacle-planner
//!
//! Pure safe Rust obstacle-avoiding UAV / drone survey mission planner with deterministic
//! parity across JavaScript (`npm`), Python (`PyPI`), C++20, and C# (`.NET`).
//!
//! Implements the [Ökmen Algorithm](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md) by Batuhan Ökmen.
//!
//! Powered by `clipper2-rust`, lazy Visibility Graph + Dijkstra shortest-path detours,
//! bounded 2-Opt segment reordering, automatic optimal angle search with 95% coverage guard,
//! photogrammetry GSD / overlap calculator, multi-battery mission splitting, and built-in
//! KML 2.2, GeoJSON, QGroundControl `.plan`, and MAVLink `QGC WPL 110` exporters.

pub mod area2d;
pub mod export;
pub mod geo;
pub mod planner;
pub mod types;

pub use area2d::{signed_polygon_area, Area2D};
pub use export::{export_geojson, export_kml, export_qgc_plan, export_waypoints};
pub use geo::{
    circle_to_geo_ring, ecef_to_geodetic, geo_at_distance_and_azimuth, geo_azimuth, geo_distance,
    geodetic_to_ecef, LocalProjection,
};
pub use planner::{
    build_simulation_track, camera_presets, compute_camera_footprint, optimize_mission,
    optimize_survey, plan_mission, plan_survey, sample_simulation_track, split_mission_by_battery,
    CoverageSegment, FreeEnds, SurveyPathPlanner,
};
pub use types::*;
