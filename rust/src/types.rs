//! Core data structures for obstacle-avoiding UAV survey mission planning.

/// Must stay well above the integer grid in area2d.rs (1e-5 m). Otherwise points on a border count as outside.
pub const GEOMETRY_TOLERANCE: f64 = 1e-4;
pub const DEFAULT_OBSTACLE_CLEARANCE: f64 = 2.0;
pub const ROUTING_TOLERANCE: f64 = 0.1;
pub const CIRCLE_SIDES: usize = 8;
pub const MAX_TRANSECT_COUNT: usize = 1000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CoordType {
    Interior,
    InteriorHoverTrigger,
    SurveyEntry,
    SurveyExit,
    Turnaround,
}

impl CoordType {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Interior => "interior",
            Self::InteriorHoverTrigger => "interiorHoverTrigger",
            Self::SurveyEntry => "surveyEntry",
            Self::SurveyExit => "surveyExit",
            Self::Turnaround => "turnaround",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum EntryLocation {
    TopLeft = 0,
    TopRight = 1,
    BottomLeft = 2,
    BottomRight = 3,
}

impl EntryLocation {
    pub fn from_index(idx: i32) -> Self {
        match idx.rem_euclid(4) {
            0 => Self::TopLeft,
            1 => Self::TopRight,
            2 => Self::BottomLeft,
            _ => Self::BottomRight,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoPoint {
    pub lat: f64,
    pub lon: f64,
    pub alt: Option<f64>,
}

impl GeoPoint {
    pub fn new(lat: f64, lon: f64) -> Self {
        Self { lat, lon, alt: None }
    }

    pub fn with_alt(lat: f64, lon: f64, alt: f64) -> Self {
        Self {
            lat,
            lon,
            alt: Some(alt),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

impl Point2D {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn add(self, other: Self) -> Self {
        Self {
            x: self.x + other.x,
            y: self.y + other.y,
        }
    }

    pub fn sub(self, other: Self) -> Self {
        Self {
            x: self.x - other.x,
            y: self.y - other.y,
        }
    }

    pub fn scale(self, s: f64) -> Self {
        Self {
            x: self.x * s,
            y: self.y * s,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line2D {
    pub a: Point2D,
    pub b: Point2D,
}

impl Line2D {
    pub fn new(a: Point2D, b: Point2D) -> Self {
        Self { a, b }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bounds2D {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PolygonObstacle {
    pub vertices: Vec<GeoPoint>,
    pub name: String,
    pub inclusion: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CircleObstacle {
    pub center: GeoPoint,
    pub radius: f64,
    pub name: String,
    pub inclusion: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Obstacle {
    Polygon(PolygonObstacle),
    Circle(CircleObstacle),
}

impl Obstacle {
    pub fn polygon(vertices: Vec<GeoPoint>, name: impl Into<String>) -> Self {
        Self::Polygon(PolygonObstacle {
            vertices,
            name: name.into(),
            inclusion: false,
        })
    }

    pub fn circle(center: GeoPoint, radius: f64, name: impl Into<String>) -> Self {
        Self::Circle(CircleObstacle {
            center,
            radius,
            name: name.into(),
            inclusion: false,
        })
    }

    pub fn is_inclusion(&self) -> bool {
        match self {
            Self::Polygon(p) => p.inclusion,
            Self::Circle(c) => c.inclusion,
        }
    }

    pub fn name(&self) -> &str {
        match self {
            Self::Polygon(p) => &p.name,
            Self::Circle(c) => &c.name,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SurveyOptions {
    pub grid_angle: f64,
    pub spacing: f64,
    pub turnaround_distance: f64,
    pub clearance: f64,
    pub boundary_inset: f64,
    pub vertex_offsets: Vec<f64>,
    pub start_vertex_index: Option<usize>,
    pub entry_point: EntryLocation,
    pub refly_90_degrees: bool,
    pub fly_alternate_transects: bool,
    pub optimize_order: bool,
    /// Let the route around obstacles start and end at any survey line.
    pub free_endpoints: bool,
    pub hover_and_capture: bool,
    pub trigger_distance: f64,
    pub altitude: f64,
    pub speed: f64,
    pub home_position: Option<GeoPoint>,
    pub route_approach: bool,
    pub route_return: bool,
    pub auto_optimize: bool,
    pub min_coverage_ratio: f64,
}

impl Default for SurveyOptions {
    fn default() -> Self {
        Self {
            grid_angle: 0.0,
            spacing: 20.0,
            turnaround_distance: 0.0,
            clearance: DEFAULT_OBSTACLE_CLEARANCE,
            boundary_inset: 0.0,
            vertex_offsets: Vec::new(),
            start_vertex_index: None,
            entry_point: EntryLocation::TopLeft,
            refly_90_degrees: false,
            fly_alternate_transects: false,
            optimize_order: true,
            free_endpoints: false,
            hover_and_capture: false,
            trigger_distance: 15.0,
            altitude: 30.0,
            speed: 5.0,
            home_position: None,
            route_approach: false,
            route_return: false,
            auto_optimize: false,
            min_coverage_ratio: 0.95,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct MissionInput {
    pub survey_polygon: Vec<GeoPoint>,
    pub obstacles: Vec<Obstacle>,
    pub options: SurveyOptions,
    pub name: String,
}

impl Default for MissionInput {
    fn default() -> Self {
        Self {
            survey_polygon: Vec::new(),
            obstacles: Vec::new(),
            options: SurveyOptions::default(),
            name: "survey-route".to_string(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TransectPoint {
    pub coord: GeoPoint,
    pub coord_type: CoordType,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlannedWaypoint {
    pub seq: usize,
    pub coord: GeoPoint,
    pub coord_type: CoordType,
    pub transect_index: usize,
    pub altitude: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PlanStats {
    pub transect_count: usize,
    pub waypoint_count: usize,
    pub total_distance: f64,
    pub coverage_distance: f64,
    pub transit_distance: f64,
    pub transition_distance: f64,
    pub raw_survey_area_sqm: f64,
    pub survey_area_sqm: f64,
    pub effective_area_sqm: f64,
    pub camera_shots: usize,
    pub hover_delay_seconds: f64,
    pub estimated_time_seconds: f64,
    pub unoptimized_distance: Option<f64>,
    pub saved_by_2opt: f64,
    pub saved_by_2opt_percent: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct PlanResult {
    pub ok: bool,
    pub error: String,
    pub error_code: String,
    pub obstacle_avoidance_active: bool,
    pub transects: Vec<Vec<TransectPoint>>,
    pub waypoints: Vec<PlannedWaypoint>,
    pub coverage_segments: Vec<(GeoPoint, GeoPoint)>,
    pub transit_segments: Vec<(GeoPoint, GeoPoint)>,
    pub approach_points: Vec<GeoPoint>,
    pub departure_points: Vec<GeoPoint>,
    pub expanded_obstacle_rings: Vec<Vec<GeoPoint>>,
    pub effective_survey_rings: Vec<Vec<GeoPoint>>,
    pub adjusted_vertices: Vec<GeoPoint>,
    pub boundary_adjusted: bool,
    pub start_vertex_index: Option<usize>,
    pub auto_optimized: bool,
    pub optimal_angle: Option<f64>,
    pub evaluated_candidates: usize,
    pub stats: Option<PlanStats>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct OptimizeOptions {
    pub coarse_step: i32,
    pub fine_radius: i32,
    pub fine_step: i32,
    pub optimize_entry: bool,
    pub clear_start_vertex: bool,
    pub min_coverage_ratio: f64,
}

impl Default for OptimizeOptions {
    fn default() -> Self {
        Self {
            coarse_step: 15,
            fine_radius: 7,
            fine_step: 1,
            optimize_entry: true,
            clear_start_vertex: false,
            min_coverage_ratio: 0.95,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct OptimizationResult {
    pub ok: bool,
    pub result: PlanResult,
    pub best_angle: f64,
    pub best_entry_point: EntryLocation,
    pub best_options: SurveyOptions,
    pub baseline_distance: Option<f64>,
    pub improvement_meters: f64,
    pub improvement_percent: f64,
    pub evaluated_candidates: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SimulationPoint {
    pub index: usize,
    pub coord: GeoPoint,
    pub label: String,
    pub seq: usize,
    pub coord_type: CoordType,
    pub role: String,
    pub cumulative_distance: f64,
    pub arrival_time: f64,
    pub departure_time: f64,
    pub hold_seconds: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SimulationLeg {
    pub index: usize,
    pub start: SimulationPoint,
    pub end: SimulationPoint,
    pub distance: f64,
    pub bearing: f64,
    pub phase: String,
    pub start_distance: f64,
    pub end_distance: f64,
    pub start_time: f64,
    pub end_time: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SimulationTrack {
    pub points: Vec<SimulationPoint>,
    pub legs: Vec<SimulationLeg>,
    pub speed: f64,
    pub total_distance: f64,
    pub total_time: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SimulationSample {
    pub coord: GeoPoint,
    pub bearing: f64,
    pub phase: String,
    pub holding: bool,
    pub leg_index: usize,
    pub leg: SimulationLeg,
    pub leg_progress: f64,
    pub traveled_distance: f64,
    pub elapsed_time: f64,
    pub progress: f64,
    pub from_point: SimulationPoint,
    pub to_point: SimulationPoint,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraPreset {
    pub id: &'static str,
    pub name: &'static str,
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    pub focal_length_mm: f64,
    pub image_width_px: u32,
    pub image_height_px: u32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraFootprintOptions {
    pub preset: String,
    pub altitude: f64,
    pub sensor_width_mm: Option<f64>,
    pub sensor_height_mm: Option<f64>,
    pub focal_length_mm: Option<f64>,
    pub image_width_px: Option<u32>,
    pub image_height_px: Option<u32>,
    pub front_overlap: f64,
    pub side_overlap: f64,
    pub landscape: bool,
}

impl Default for CameraFootprintOptions {
    fn default() -> Self {
        Self {
            preset: "mavic3e".to_string(),
            altitude: 30.0,
            sensor_width_mm: None,
            sensor_height_mm: None,
            focal_length_mm: None,
            image_width_px: None,
            image_height_px: None,
            front_overlap: 80.0,
            side_overlap: 70.0,
            landscape: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraFootprint {
    pub preset: String,
    pub altitude: f64,
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    pub focal_length_mm: f64,
    pub image_width_px: u32,
    pub image_height_px: u32,
    pub front_overlap: f64,
    pub side_overlap: f64,
    pub landscape: bool,
    pub footprint_width_m: f64,
    pub footprint_height_m: f64,
    pub gsd_cm_per_px: f64,
    pub spacing: f64,
    pub trigger_distance: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BatteryMissionPart {
    pub index: usize,
    pub color: String,
    pub home_position: GeoPoint,
    pub result: PlanResult,
    pub transects: Vec<Vec<TransectPoint>>,
    pub waypoints: Vec<PlannedWaypoint>,
    pub coverage_segments: Vec<(GeoPoint, GeoPoint)>,
    pub transit_segments: Vec<(GeoPoint, GeoPoint)>,
    pub approach_points: Vec<GeoPoint>,
    pub departure_points: Vec<GeoPoint>,
    pub total_distance: f64,
    pub coverage_distance: f64,
    pub estimated_time_seconds: f64,
    pub waypoint_count: usize,
    pub transect_count: usize,
    pub camera_shots: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BatterySplitResult {
    pub ok: bool,
    pub battery_count: usize,
    pub max_flight_time_sec: f64,
    pub reserve_percent: f64,
    pub usable_time_sec: f64,
    pub missions: Vec<BatteryMissionPart>,
}
