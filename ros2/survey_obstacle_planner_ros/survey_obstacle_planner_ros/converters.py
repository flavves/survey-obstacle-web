"""Pure-Python ROS 2 ENU & MAVROS conversion helpers (zero rclpy dependency).

Delegates all geometry and path-planning logic to the ``survey-obstacle-planner``
PyPI package so there is zero algorithm duplication across ecosystems.
"""

from __future__ import annotations

import json
import math
from typing import Any

from survey_obstacle_planner import (
    CircleObstacle,
    CoordType,
    EntryLocation,
    GeoPoint,
    LocalProjection,
    MissionInput,
    Obstacle,
    PlanResult,
    PolygonObstacle,
    SurveyOptions,
    export_mission,
    load_mission,
    optimize_survey,
    plan_survey,
)
from survey_obstacle_planner.models import coerce_geo_point


def _parse_obstacle(raw: dict[str, Any], index: int) -> Obstacle | None:
    obs_type = str(raw.get("type", "polygon")).strip().lower()
    name = str(raw.get("name") or f"Obstacle #{index + 1}")
    inclusion = bool(raw.get("inclusion", False))

    if obs_type == "circle" or ("center" in raw and "radius" in raw):
        center = coerce_geo_point(raw["center"])
        radius = float(raw["radius"])
        if radius <= 0.0:
            return None
        return CircleObstacle(center=center, radius=radius, name=name, inclusion=inclusion)

    verts_raw = raw.get("vertices") or raw.get("polygon") or []
    verts = [coerce_geo_point(pt) for pt in verts_raw]
    if len(verts) < 3:
        return None
    return PolygonObstacle(vertices=verts, name=name, inclusion=inclusion)


def _apply_option_overrides(base: SurveyOptions, raw_opts: dict[str, Any]) -> SurveyOptions:
    if not raw_opts:
        return base

    def pick(snake: str, camel: str, default: Any) -> Any:
        if snake in raw_opts:
            return raw_opts[snake]
        if camel in raw_opts:
            return raw_opts[camel]
        return default

    home_raw = pick("home_position", "homePosition", base.home_position)
    home = coerce_geo_point(home_raw) if home_raw is not None else None

    start_idx_raw = pick("start_vertex_index", "startVertexIndex", base.start_vertex_index)
    start_idx = int(start_idx_raw) if start_idx_raw is not None else None

    entry_raw = pick("entry_point", "entryPoint", int(base.entry_point))
    entry = EntryLocation(int(entry_raw) % 4)

    offsets_raw = pick("vertex_offsets", "vertexOffsets", base.vertex_offsets)
    offsets = [float(v) for v in offsets_raw] if offsets_raw is not None else []

    return SurveyOptions(
        grid_angle=float(pick("grid_angle", "gridAngle", base.grid_angle)),
        spacing=float(pick("spacing", "spacing", base.spacing)),
        turnaround_distance=float(pick("turnaround_distance", "turnaroundDistance", base.turnaround_distance)),
        clearance=float(pick("clearance", "clearance", base.clearance)),
        boundary_inset=float(pick("boundary_inset", "boundaryInset", base.boundary_inset)),
        vertex_offsets=offsets,
        start_vertex_index=start_idx,
        entry_point=entry,
        refly_90_degrees=bool(pick("refly_90_degrees", "refly90Degrees", base.refly_90_degrees)),
        fly_alternate_transects=bool(
            pick("fly_alternate_transects", "flyAlternateTransects", base.fly_alternate_transects)
        ),
        optimize_order=bool(pick("optimize_order", "optimizeOrder", base.optimize_order)),
        free_endpoints=bool(pick("free_endpoints", "freeEndpoints", base.free_endpoints)),
        hover_and_capture=bool(pick("hover_and_capture", "hoverAndCapture", base.hover_and_capture)),
        trigger_distance=float(pick("trigger_distance", "triggerDistance", base.trigger_distance)),
        altitude=float(pick("altitude", "altitude", base.altitude)),
        speed=float(pick("speed", "speed", base.speed)),
        home_position=home,
        route_approach=bool(pick("route_approach", "routeApproach", base.route_approach)),
        route_return=bool(pick("route_return", "routeReturn", base.route_return)),
        auto_optimize=bool(pick("auto_optimize", "autoOptimize", base.auto_optimize)),
        lang=str(pick("lang", "lang", base.lang)),
    )


def parse_mission_request(
    payload: str | dict[str, Any],
    *,
    default_clearance: float = 2.0,
    default_altitude: float = 30.0,
) -> tuple[MissionInput, dict[str, Any]]:
    """Parse a JSON mission request into ``(MissionInput, request_meta)``."""
    data = json.loads(payload) if isinstance(payload, str) else dict(payload)
    raw_opts = dict(data.get("options") or {})

    if data.get("content"):
        mission = load_mission(data["content"], input_format=data.get("input_format"))
        mission.options = _apply_option_overrides(mission.options, raw_opts)
    else:
        raw_poly = data.get("survey_polygon") or data.get("surveyPolygon") or []
        survey_polygon = [coerce_geo_point(pt) for pt in raw_poly]
        obstacles: list[Obstacle] = []
        for idx, raw_obs in enumerate(data.get("obstacles") or []):
            parsed = _parse_obstacle(raw_obs, idx)
            if parsed is not None:
                obstacles.append(parsed)
        base_opts = SurveyOptions(clearance=float(default_clearance), altitude=float(default_altitude))
        opts = _apply_option_overrides(base_opts, raw_opts)
        mission = MissionInput(
            survey_polygon=survey_polygon,
            obstacles=obstacles,
            options=opts,
            name=str(data.get("name") or "ros2-survey-route"),
        )

    meta = {
        "frame_id": str(data.get("frame_id") or "map"),
        "export_format": data.get("export_format"),
        "min_coverage_ratio": float(data.get("min_coverage_ratio", 0.95)),
        "clear_start_vertex": bool(data.get("clear_start_vertex", False)),
    }
    return mission, meta


def plan_result_to_enu_poses(
    result: PlanResult,
    origin: GeoPoint,
) -> list[dict[str, Any]]:
    """Convert planned WGS84 waypoints to ROS 2 REP-103 ENU poses (x=East, y=North, z=Up)."""
    if not result.ok or not result.waypoints:
        return []

    proj = LocalProjection(origin)
    locals_xy = [proj.to_local(wp.coord) for wp in result.waypoints]
    poses: list[dict[str, Any]] = []
    n = len(result.waypoints)

    for idx, wp in enumerate(result.waypoints):
        x, y = locals_xy[idx]
        if idx + 1 < n:
            nx, ny = locals_xy[idx + 1]
            yaw = math.atan2(ny - y, nx - x)
        elif idx > 0:
            px, py = locals_xy[idx - 1]
            yaw = math.atan2(y - py, x - px)
        else:
            yaw = 0.0

        half_yaw = yaw * 0.5
        poses.append(
            {
                "seq": wp.seq,
                "coord_type": wp.coord_type.value,
                "transect_index": wp.transect_index,
                "x": x,
                "y": y,
                "z": wp.altitude,
                "yaw": yaw,
                "qx": 0.0,
                "qy": 0.0,
                "qz": math.sin(half_yaw),
                "qw": math.cos(half_yaw),
            }
        )
    return poses


def plan_result_to_mavros_waypoints(
    result: PlanResult,
    mission: MissionInput,
) -> list[dict[str, Any]]:
    """Convert a ``PlanResult`` into MAVROS ``mavros_msgs/msg/Waypoint`` dictionaries."""
    if not result.ok or not result.waypoints:
        return []

    opts = mission.options
    trigger_dist = max(0.0, float(opts.trigger_distance))
    items: list[dict[str, Any]] = []

    for i, wp in enumerate(result.waypoints):
        hold = (
            1.0
            if (
                opts.hover_and_capture
                and wp.coord_type
                in (CoordType.SURVEY_ENTRY, CoordType.SURVEY_EXIT, CoordType.INTERIOR_HOVER_TRIGGER)
            )
            else 0.0
        )
        items.append(
            {
                "frame": 3,  # FRAME_GLOBAL_REL_ALT
                "command": 16,  # MAV_CMD_NAV_WAYPOINT
                "is_current": i == 0,
                "autocontinue": True,
                "param1": hold,
                "param2": 0.0,
                "param3": 0.0,
                "param4": 0.0,
                "x_lat": wp.coord.lat,
                "y_long": wp.coord.lon,
                "z_alt": wp.altitude,
            }
        )
        if not opts.hover_and_capture and trigger_dist > 0.0:
            if wp.coord_type == CoordType.SURVEY_ENTRY:
                items.append(
                    {
                        "frame": 2,  # FRAME_MISSION
                        "command": 206,  # MAV_CMD_DO_SET_CAM_TRIGG_DIST
                        "is_current": False,
                        "autocontinue": True,
                        "param1": trigger_dist,
                        "param2": 0.0,
                        "param3": 1.0,
                        "param4": 0.0,
                        "x_lat": 0.0,
                        "y_long": 0.0,
                        "z_alt": 0.0,
                    }
                )
            elif wp.coord_type == CoordType.SURVEY_EXIT:
                items.append(
                    {
                        "frame": 2,
                        "command": 206,
                        "is_current": False,
                        "autocontinue": True,
                        "param1": 0.0,
                        "param2": 0.0,
                        "param3": 0.0,
                        "param4": 0.0,
                        "x_lat": 0.0,
                        "y_long": 0.0,
                        "z_alt": 0.0,
                    }
                )

    if opts.route_return:
        items.append(
            {
                "frame": 2,
                "command": 20,  # MAV_CMD_NAV_RETURN_TO_LAUNCH
                "is_current": False,
                "autocontinue": True,
                "param1": 0.0,
                "param2": 0.0,
                "param3": 0.0,
                "param4": 0.0,
                "x_lat": 0.0,
                "y_long": 0.0,
                "z_alt": 0.0,
            }
        )

    return items


def plan_mission_request(
    payload: str | dict[str, Any],
    *,
    default_clearance: float = 2.0,
    default_altitude: float = 30.0,
    auto_optimize: bool = False,
) -> dict[str, Any]:
    """Plan a survey mission from a ROS 2 JSON request and return ENU poses, MAVROS items, and stats."""
    mission, meta = parse_mission_request(
        payload,
        default_clearance=default_clearance,
        default_altitude=default_altitude,
    )
    should_optimize = bool(auto_optimize or mission.options.auto_optimize)

    if should_optimize:
        opt = optimize_survey(
            mission,
            clear_start_vertex=meta["clear_start_vertex"],
            min_coverage_ratio=meta["min_coverage_ratio"],
        )
        result = opt.result
        mission.options = opt.best_options
    else:
        result = plan_survey(mission)

    origin = (
        mission.options.home_position
        if mission.options.home_position is not None
        else (mission.survey_polygon[0] if mission.survey_polygon else GeoPoint(0.0, 0.0))
    )

    if not result.ok or result.stats is None:
        return {
            "ok": False,
            "error": result.error,
            "error_code": result.error_code,
            "frame_id": meta["frame_id"],
            "origin": {"lat": origin.lat, "lon": origin.lon},
            "enu_poses": [],
            "mavros_waypoints": [],
        }

    enu_poses = plan_result_to_enu_poses(result, origin)
    mavros_waypoints = plan_result_to_mavros_waypoints(result, mission)

    response: dict[str, Any] = {
        "ok": True,
        "frame_id": meta["frame_id"],
        "origin": {"lat": origin.lat, "lon": origin.lon},
        "obstacle_avoidance_active": result.obstacle_avoidance_active,
        "auto_optimized": result.auto_optimized,
        "optimal_angle": result.optimal_angle,
        "stats": {
            "transect_count": result.stats.transect_count,
            "waypoint_count": result.stats.waypoint_count,
            "total_distance": round(result.stats.total_distance, 3),
            "coverage_distance": round(result.stats.coverage_distance, 3),
            "transit_distance": round(result.stats.transit_distance, 3),
            "estimated_time_seconds": round(result.stats.estimated_time_seconds, 2),
            "camera_shots": result.stats.camera_shots,
        },
        "enu_poses": enu_poses,
        "mavros_waypoints": mavros_waypoints,
    }

    export_fmt = meta.get("export_format")
    if export_fmt:
        exported = export_mission(result, mission, fmt=str(export_fmt))
        if isinstance(exported, str):
            response["exported_format"] = str(export_fmt)
            response["exported_content"] = exported

    return response
