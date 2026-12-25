"""Data models for the obstacle-avoiding UAV survey mission planner."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import Union


class CoordType(str, Enum):
    """Waypoint semantic role matching QGroundControl's TransectStyleComplexItem."""

    INTERIOR = "interior"
    INTERIOR_HOVER_TRIGGER = "interiorHoverTrigger"
    SURVEY_ENTRY = "surveyEntry"
    SURVEY_EXIT = "surveyExit"
    TURNAROUND = "turnaround"


class EntryLocation(IntEnum):
    """Survey grid entry corner matching QGroundControl's SurveyComplexItem::EntryLocation."""

    TOP_LEFT = 0
    TOP_RIGHT = 1
    BOTTOM_LEFT = 2
    BOTTOM_RIGHT = 3


@dataclass(frozen=True)
class GeoPoint:
    """WGS84 geographic coordinate."""

    lat: float
    lon: float
    alt: float | None = None

    def to_tuple(self) -> tuple[float, float]:
        return (self.lat, self.lon)


@dataclass
class PolygonObstacle:
    """Polygonal geofence obstacle (exclusion fence by default)."""

    vertices: list[GeoPoint]
    name: str = ""
    inclusion: bool = False


@dataclass
class CircleObstacle:
    """Circular geofence obstacle (exclusion fence by default)."""

    center: GeoPoint
    radius: float
    name: str = ""
    inclusion: bool = False


Obstacle = Union[PolygonObstacle, CircleObstacle]


@dataclass
class SurveyOptions:
    """Configuration options for obstacle-avoiding survey planning."""

    grid_angle: float = 0.0
    spacing: float = 20.0
    turnaround_distance: float = 0.0
    clearance: float = 2.0
    boundary_inset: float = 0.0
    vertex_offsets: list[float] = field(default_factory=list)
    start_vertex_index: int | None = None
    entry_point: EntryLocation = EntryLocation.TOP_LEFT
    refly_90_degrees: bool = False
    fly_alternate_transects: bool = False
    optimize_order: bool = True
    free_endpoints: bool = False
    hover_and_capture: bool = False
    trigger_distance: float = 15.0
    altitude: float = 30.0
    speed: float = 5.0
    home_position: GeoPoint | None = None
    route_approach: bool = False
    route_return: bool = False
    auto_optimize: bool = False
    lang: str = "en"


@dataclass
class MissionInput:
    """Complete survey mission input (area + obstacles + options)."""

    survey_polygon: list[GeoPoint]
    obstacles: list[Obstacle] = field(default_factory=list)
    options: SurveyOptions = field(default_factory=SurveyOptions)
    name: str = "survey-route"


@dataclass(frozen=True)
class PlannedWaypoint:
    """Single ordered navigation waypoint in the generated mission."""

    seq: int
    coord: GeoPoint
    coord_type: CoordType
    transect_index: int
    altitude: float


@dataclass(frozen=True)
class PlanStats:
    """Quantitative metrics for a planned mission."""

    transect_count: int
    waypoint_count: int
    total_distance: float
    coverage_distance: float
    transit_distance: float
    transition_distance: float
    raw_survey_area_sqm: float
    survey_area_sqm: float
    effective_area_sqm: float
    camera_shots: int
    hover_delay_seconds: float
    estimated_time_seconds: float
    unoptimized_distance: float | None = None
    saved_by_2opt: float = 0.0
    saved_by_2opt_percent: float = 0.0


@dataclass
class PlanResult:
    """Output of survey planning including route geometry, obstacles, and metrics."""

    ok: bool
    error: str = ""
    error_code: str = ""
    obstacle_avoidance_active: bool = False
    transects: list[list[tuple[GeoPoint, CoordType]]] = field(default_factory=list)
    waypoints: list[PlannedWaypoint] = field(default_factory=list)
    coverage_segments: list[tuple[GeoPoint, GeoPoint]] = field(default_factory=list)
    transit_segments: list[tuple[GeoPoint, GeoPoint]] = field(default_factory=list)
    approach_points: list[GeoPoint] = field(default_factory=list)
    departure_points: list[GeoPoint] = field(default_factory=list)
    expanded_obstacle_rings: list[list[GeoPoint]] = field(default_factory=list)
    effective_survey_rings: list[list[GeoPoint]] = field(default_factory=list)
    adjusted_vertices: list[GeoPoint] = field(default_factory=list)
    boundary_adjusted: bool = False
    start_vertex_index: int | None = None
    auto_optimized: bool = False
    optimal_angle: float | None = None
    evaluated_candidates: int = 0
    stats: PlanStats | None = None


@dataclass
class OptimizationResult:
    """Result of automatic angle/entry route optimization."""

    ok: bool
    result: PlanResult
    best_angle: float
    best_entry_point: EntryLocation
    best_options: SurveyOptions
    baseline_distance: float | None = None
    improvement_meters: float = 0.0
    improvement_percent: float = 0.0
    evaluated_candidates: int = 0


@dataclass(frozen=True)
class SimulationPoint:
    """Node on a time-parameterized mission simulation track."""

    index: int
    coord: GeoPoint
    label: str
    seq: int
    coord_type: CoordType
    role: str
    cumulative_distance: float
    arrival_time: float
    departure_time: float
    hold_seconds: float


@dataclass(frozen=True)
class SimulationLeg:
    """Directed segment between two consecutive simulation points."""

    index: int
    start: SimulationPoint
    end: SimulationPoint
    distance: float
    bearing: float
    phase: str
    start_distance: float
    end_distance: float
    start_time: float
    end_time: float


@dataclass(frozen=True)
class SimulationTrack:
    """Full mission simulation track for playback or telemetry sampling."""

    points: list[SimulationPoint]
    legs: list[SimulationLeg]
    speed: float
    total_distance: float
    total_time: float


@dataclass(frozen=True)
class SimulationSample:
    """Instantaneous vehicle state sampled along a SimulationTrack."""

    coord: GeoPoint
    bearing: float
    phase: str
    holding: bool
    leg_index: int
    leg: SimulationLeg
    leg_progress: float
    traveled_distance: float
    elapsed_time: float
    progress: float
    from_point: SimulationPoint
    to_point: SimulationPoint


@dataclass(frozen=True)
class CameraPreset:
    """Photogrammetry camera sensor and lens specification."""

    id: str
    name: str
    sensor_width_mm: float
    sensor_height_mm: float
    focal_length_mm: float
    image_width_px: int
    image_height_px: int
    dji_profile: str = "mavic3e"


@dataclass(frozen=True)
class CameraFootprint:
    """Computed ground footprint, GSD, transect spacing, and camera trigger spacing."""

    preset: str
    altitude: float
    sensor_width_mm: float
    sensor_height_mm: float
    focal_length_mm: float
    image_width_px: int
    image_height_px: int
    front_overlap: float
    side_overlap: float
    landscape: bool
    footprint_width_m: float
    footprint_height_m: float
    gsd_cm_per_px: float
    spacing: float
    trigger_distance: float


@dataclass(frozen=True)
class DjiDroneProfile:
    """DJI WPML 1.0.2 aircraft and payload enum identifiers."""

    id: str
    name: str
    drone_enum_value: int
    drone_sub_enum_value: int
    payload_enum_value: int
    payload_position_index: int = 0


@dataclass
class BatteryMissionPart:
    """Single battery flight segment produced by multi-battery splitting."""

    index: int
    color: str
    home_position: GeoPoint
    result: PlanResult
    transects: list[list[tuple[GeoPoint, CoordType]]]
    waypoints: list[PlannedWaypoint]
    coverage_segments: list[tuple[GeoPoint, GeoPoint]]
    transit_segments: list[tuple[GeoPoint, GeoPoint]]
    approach_points: list[GeoPoint]
    departure_points: list[GeoPoint]
    total_distance: float
    coverage_distance: float
    estimated_time_seconds: float
    waypoint_count: int
    transect_count: int
    camera_shots: int


@dataclass
class BatterySplitResult:
    """Output of splitting a survey mission across multiple batteries."""

    ok: bool
    battery_count: int
    max_flight_time_sec: float
    reserve_percent: float
    usable_time_sec: float
    missions: list[BatteryMissionPart] = field(default_factory=list)


def coerce_geo_point(item: GeoPoint | Sequence[float] | dict) -> GeoPoint:
    """Convert GeoPoint, (lat, lon[, alt]) sequence, or dict to GeoPoint."""
    if isinstance(item, GeoPoint):
        return item
    if isinstance(item, dict):
        return GeoPoint(
            lat=float(item["lat"]),
            lon=float(item["lon"]),
            alt=float(item["alt"]) if item.get("alt") is not None else None,
        )
    if len(item) >= 3 and item[2] is not None:
        return GeoPoint(lat=float(item[0]), lon=float(item[1]), alt=float(item[2]))
    return GeoPoint(lat=float(item[0]), lon=float(item[1]))
