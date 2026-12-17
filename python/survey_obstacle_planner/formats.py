"""Mission format loaders, exporters, and conversion API.

Supported input formats:
  - QGroundControl ``.plan`` (Survey ComplexItem + GeoFence polygons/circles + Home)
  - KML 2.2 (``.kml``)
  - GeoJSON (``.geojson`` / ``.json``)
  - MAVLink Mission Waypoints (``QGC WPL 110``, ``.waypoints``)

Supported output formats:
  - QGroundControl ``.plan`` (``plan``)
  - KML 2.2 (``kml``)
  - GeoJSON RFC 7946 (``geojson``)
  - MAVLink Mission Waypoints ``QGC WPL 110`` (``waypoints`` / ``wpl``)
  - GPX 1.1 (``gpx``)
  - CSV (``csv``)
"""

from __future__ import annotations

import csv
import io
import json
import math
import time
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Union
from xml.sax.saxutils import escape as xml_escape

from .geo import circle_to_geo_ring, geo_distance
from .i18n import (
    get_effective_survey_area_names,
    get_kml_labels,
    get_survey_area_names,
    normalize_lang,
)
from .models import (
    BatteryMissionPart,
    BatterySplitResult,
    CircleObstacle,
    CoordType,
    DjiDroneProfile,
    EntryLocation,
    GeoPoint,
    MissionInput,
    Obstacle,
    OptimizationResult,
    PlannedWaypoint,
    PlanResult,
    PolygonObstacle,
    SurveyOptions,
)
from .planner import coord_type_label, optimize_survey, plan_survey, split_mission_by_battery

SourceLike = Union[str, Path, dict[str, Any], MissionInput]

FORMAT_ALIASES = {
    "plan": "plan",
    "qgc": "plan",
    "qgc_plan": "plan",
    "qgc-plan": "plan",
    "kml": "kml",
    "kmz": "kmz",
    "dji": "kmz",
    "wpml": "kmz",
    "dji_kmz": "kmz",
    "dji-kmz": "kmz",
    "geojson": "geojson",
    "json": "geojson",
    "waypoints": "waypoints",
    "wpl": "waypoints",
    "mavlink": "waypoints",
    "gpx": "gpx",
    "csv": "csv",
}

EXTENSION_FORMATS = {
    ".plan": "plan",
    ".kml": "kml",
    ".kmz": "kmz",
    ".geojson": "geojson",
    ".json": "geojson",
    ".waypoints": "waypoints",
    ".wpl": "waypoints",
    ".gpx": "gpx",
    ".csv": "csv",
}

DJI_DRONE_PROFILES: dict[str, DjiDroneProfile] = {
    "mavic3e": DjiDroneProfile("mavic3e", "DJI Mavic 3 Enterprise (M3E)", 77, 0, 66, 0),
    "mavic3t": DjiDroneProfile("mavic3t", "DJI Mavic 3 Thermal (M3T)", 77, 1, 67, 0),
    "mavic3m": DjiDroneProfile("mavic3m", "DJI Mavic 3 Multispectral (M3M)", 77, 2, 68, 0),
    "matrice30": DjiDroneProfile("matrice30", "DJI Matrice 30 / 30T", 67, 0, 52, 0),
    "m300_p1": DjiDroneProfile("m300_p1", "DJI Matrice 300/350 RTK + P1", 60, 0, 50, 0),
}

@dataclass
class RoutedMission:
    """Combined result returned by :func:`route_mission`.

    Supports fluent mission updates mirroring the interactive planner:
    changing any parameter via :meth:`with_options`, :meth:`set_start_vertex`,
    :meth:`clear_start_vertex`, or :meth:`set_vertex_offset` deactivates
    ``auto_optimized``; calling :meth:`optimize` re-runs automatic angle & entry
    optimization and returns to the optimal state.
    """

    mission: MissionInput
    result: PlanResult
    output_format: str | None = None
    content: str | bytes | None = None
    optimization: OptimizationResult | None = None

    @property
    def ok(self) -> bool:
        return self.result.ok

    @property
    def stats(self):
        return self.result.stats

    @property
    def waypoints(self):
        return self.result.waypoints

    @property
    def auto_optimized(self) -> bool:
        return bool(self.result.auto_optimized)

    @property
    def optimal_angle(self) -> float | None:
        return self.result.optimal_angle

    def with_options(self, **overrides: Any) -> RoutedMission:
        """Return a replanned mission with updated options (drops auto_optimize unless explicitly True)."""
        next_overrides = dict(overrides)
        auto_opt = bool(next_overrides.pop("auto_optimize", False))
        return route_mission(
            self.mission,
            output_format=self.output_format,
            auto_optimize=auto_opt,
            **next_overrides,
        )

    def optimize(
        self,
        *,
        clear_start_vertex: bool = False,
        optimize_entry: bool = True,
    ) -> RoutedMission:
        """Re-run automatic angle/entry optimization and return to the optimal route."""
        return route_mission(
            self.mission,
            output_format=self.output_format,
            auto_optimize=True,
            clear_start_vertex=clear_start_vertex,
            optimize_entry=optimize_entry,
        )

    def set_start_vertex(self, index: int) -> RoutedMission:
        """Pin the survey start point to a 0-based polygon corner index (disables auto_optimize)."""
        return self.with_options(start_vertex_index=int(index))

    def clear_start_vertex(self) -> RoutedMission:
        """Clear any pinned polygon start corner selection (disables auto_optimize)."""
        return self.with_options(start_vertex_index=None)

    def set_vertex_offset(self, index: int, meters: float) -> RoutedMission:
        """Shrink (+m) or expand (-m) an individual polygon corner and replan."""
        n = len(self.mission.survey_polygon)
        if index < 0 or index >= n:
            raise IndexError(f"Vertex index {index} out of range for polygon with {n} vertices.")
        offsets = list(self.mission.options.vertex_offsets)
        while len(offsets) < n:
            offsets.append(0.0)
        offsets = offsets[:n]
        offsets[index] = float(meters)
        return self.with_options(vertex_offsets=offsets)

    def reset_vertex_offsets(self) -> RoutedMission:
        """Reset all per-corner shrink/expand offsets to 0 m and replan."""
        return self.with_options(vertex_offsets=[])

    def split_by_battery(
        self,
        *,
        max_flight_time_sec: float = 900.0,
        reserve_percent: float = 20.0,
    ) -> BatterySplitResult:
        """Split this routed mission into multiple battery flights with obstacle-avoiding swap legs."""
        return split_mission_by_battery(
            self.result,
            survey_polygon=self.mission.survey_polygon,
            obstacles=self.mission.obstacles,
            options=self.mission.options,
            max_flight_time_sec=max_flight_time_sec,
            reserve_percent=reserve_percent,
        )

    def export(
        self,
        fmt: str,
        *,
        drone_profile: str = "mavic3e",
        battery_missions: list[BatteryMissionPart] | None = None,
    ) -> str | bytes:
        return export_mission(
            self.result,
            self.mission,
            fmt=fmt,
            drone_profile=drone_profile,
            battery_missions=battery_missions,
        )

    def save(
        self,
        path: str | Path,
        fmt: str | None = None,
        *,
        drone_profile: str = "mavic3e",
        battery_missions: list[BatteryMissionPart] | None = None,
    ) -> Path:
        target = Path(path)
        resolved_fmt = normalize_format(fmt) if fmt else infer_format_from_path(target)
        data = export_mission(
            self.result,
            self.mission,
            fmt=resolved_fmt,
            drone_profile=drone_profile,
            battery_missions=battery_missions,
        )
        if isinstance(data, bytes):
            target.write_bytes(data)
        else:
            target.write_text(data, encoding="utf-8")
        return target


def normalize_format(fmt: str) -> str:
    key = fmt.strip().lower().lstrip(".")
    if key not in FORMAT_ALIASES:
        supported = ", ".join(sorted(set(FORMAT_ALIASES.values())))
        raise ValueError(f"Unsupported format {fmt!r}. Supported formats: {supported}")
    return FORMAT_ALIASES[key]


def infer_format_from_path(path: str | Path) -> str:
    ext = Path(path).suffix.lower()
    if ext not in EXTENSION_FORMATS:
        raise ValueError(f"Cannot infer mission format from file extension {ext!r}.")
    return EXTENSION_FORMATS[ext]


def _read_text_and_name(source: str | Path) -> tuple[str, str | None, str | None]:
    """Return (text_content, inferred_name, inferred_format_from_ext)."""
    if isinstance(source, Path):
        return source.read_text(encoding="utf-8"), source.stem, EXTENSION_FORMATS.get(source.suffix.lower())
    # If string looks like a file path (single line and exists on disk), read it
    if "\n" not in source and len(source) < 512:
        p = Path(source)
        if p.is_file():
            return p.read_text(encoding="utf-8"), p.stem, EXTENSION_FORMATS.get(p.suffix.lower())
    return source, None, None


def _strip_closing_vertex(ring: list[GeoPoint]) -> list[GeoPoint]:
    if len(ring) > 1 and abs(ring[0].lat - ring[-1].lat) < 1e-9 and abs(ring[0].lon - ring[-1].lon) < 1e-9:
        return ring[:-1]
    return ring


# =========================================================================
# Loaders
# =========================================================================


def load_qgc_plan(source: str | Path | dict[str, Any]) -> MissionInput:
    """Parse a QGroundControl ``.plan`` file, JSON string, or dictionary into a :class:`MissionInput`."""
    name = "qgc-mission"
    if isinstance(source, dict):
        data = source
    else:
        text, stem, _ = _read_text_and_name(source)
        if stem:
            name = stem
        data = json.loads(text)

    if data.get("fileType") and data.get("fileType") != "Plan":
        raise ValueError(f"Expected QGC fileType='Plan', got {data.get('fileType')!r}")

    mission_obj = data.get("mission") or {}
    geofence_obj = data.get("geoFence") or {}

    # Home position
    home_pos: GeoPoint | None = None
    planned_home = mission_obj.get("plannedHomePosition")
    if (
        isinstance(planned_home, list)
        and len(planned_home) >= 2
        and all(isinstance(v, (int, float)) and math.isfinite(v) for v in planned_home[:2])
    ):
        alt = float(planned_home[2]) if len(planned_home) >= 3 and planned_home[2] is not None else None
        home_pos = GeoPoint(lat=float(planned_home[0]), lon=float(planned_home[1]), alt=alt)

    # GeoFence obstacles (polygons + circles)
    obstacles: list[Obstacle] = []
    inclusion_fallback: list[GeoPoint] | None = None
    for idx, poly_obj in enumerate(geofence_obj.get("polygons") or []):
        raw_coords = poly_obj.get("polygon") or []
        verts = _strip_closing_vertex(
            [GeoPoint(lat=float(c[0]), lon=float(c[1])) for c in raw_coords if len(c) >= 2]
        )
        if len(verts) < 3:
            continue
        is_incl = bool(poly_obj.get("inclusion", False))
        if is_incl and inclusion_fallback is None:
            inclusion_fallback = verts
        obstacles.append(PolygonObstacle(vertices=verts, name=f"Fence Polygon #{idx + 1}", inclusion=is_incl))

    for idx, circ_obj in enumerate(geofence_obj.get("circles") or []):
        inner = circ_obj.get("circle") or circ_obj
        center_raw = inner.get("center") or []
        radius = float(inner.get("radius", 0.0))
        if len(center_raw) >= 2 and radius > 0:
            obstacles.append(
                CircleObstacle(
                    center=GeoPoint(lat=float(center_raw[0]), lon=float(center_raw[1])),
                    radius=radius,
                    name=f"Fence Circle #{idx + 1}",
                    inclusion=bool(circ_obj.get("inclusion", False)),
                )
            )

    # Extract survey polygon and parameters from Survey ComplexItem (v3/v4/v5)
    survey_polygon: list[GeoPoint] = []
    options = SurveyOptions(
        speed=float(mission_obj.get("cruiseSpeed") or 5.0),
        home_position=home_pos,
    )
    has_rtl = False
    simple_waypoints: list[GeoPoint] = []

    for item in mission_obj.get("items") or []:
        item_type = item.get("type")
        if item_type == "ComplexItem" and item.get("complexItemType") == "survey" and not survey_polygon:
            raw_poly = item.get("polygon") or []
            survey_polygon = _strip_closing_vertex(
                [GeoPoint(lat=float(c[0]), lon=float(c[1])) for c in raw_poly if len(c) >= 2]
            )
            if "angle" in item:
                options.grid_angle = float(item["angle"])
            if "entryLocation" in item:
                options.entry_point = EntryLocation(int(item["entryLocation"]) % 4)
            if "flyAlternateTransects" in item:
                options.fly_alternate_transects = bool(item["flyAlternateTransects"])

            # V4/V5 TransectStyleComplexItem block
            ts = item.get("TransectStyleComplexItem") or {}
            if "TurnAroundDistance" in ts:
                options.turnaround_distance = float(ts["TurnAroundDistance"])
            if "HoverAndCapture" in ts:
                options.hover_and_capture = bool(ts["HoverAndCapture"])
            if "Refly90Degrees" in ts:
                options.refly_90_degrees = bool(ts["Refly90Degrees"])
            cam = ts.get("CameraCalc") or {}
            if "AdjustedFootprintSide" in cam and float(cam["AdjustedFootprintSide"]) > 0:
                options.spacing = float(cam["AdjustedFootprintSide"])
            if "AdjustedFootprintFrontal" in cam and float(cam["AdjustedFootprintFrontal"]) > 0:
                options.trigger_distance = float(cam["AdjustedFootprintFrontal"])
            if "DistanceToSurface" in cam and float(cam["DistanceToSurface"]) > 0:
                options.altitude = float(cam["DistanceToSurface"])

            # V3 legacy grid block
            grid = item.get("grid") or {}
            if "angle" in grid:
                options.grid_angle = float(grid["angle"])
            if "spacing" in grid and float(grid["spacing"]) > 0:
                options.spacing = float(grid["spacing"])
            if "altitude" in grid and float(grid["altitude"]) > 0:
                options.altitude = float(grid["altitude"])
            if "turnAroundDistance" in grid:
                options.turnaround_distance = float(grid["turnAroundDistance"])
            if "entryLocation" in grid:
                options.entry_point = EntryLocation(int(grid["entryLocation"]) % 4)
            if "hoverAndCapture" in item:
                options.hover_and_capture = bool(item["hoverAndCapture"])
            if "refly90Degrees" in item:
                options.refly_90_degrees = bool(item["refly90Degrees"])
            if "cameraTriggerDistance" in item and float(item["cameraTriggerDistance"]) > 0:
                options.trigger_distance = float(item["cameraTriggerDistance"])

        elif item_type == "SimpleItem":
            cmd = int(item.get("command") or 0)
            params = item.get("params") or []
            if cmd == 20:  # MAV_CMD_NAV_RETURN_TO_LAUNCH
                has_rtl = True
            elif cmd == 16 and len(params) >= 6:
                lat, lon = params[4], params[5]
                if isinstance(lat, (int, float)) and isinstance(lon, (int, float)) and (lat != 0 or lon != 0):
                    simple_waypoints.append(GeoPoint(lat=float(lat), lon=float(lon)))
                    if len(params) >= 7 and isinstance(params[6], (int, float)) and params[6] > 0:
                        options.altitude = float(params[6])

    if home_pos is not None:
        options.route_approach = True
        options.route_return = has_rtl

    # Fallback if plan had no Survey ComplexItem: try inclusion polygon or simple waypoints
    if not survey_polygon:
        if inclusion_fallback is not None:
            survey_polygon = inclusion_fallback
        elif len(simple_waypoints) >= 3:
            survey_polygon = _strip_closing_vertex(simple_waypoints)

    return MissionInput(survey_polygon=survey_polygon, obstacles=obstacles, options=options, name=name)


def _local_tag(tag: str) -> str:
    return tag.rsplit("}", 1)[-1] if "}" in tag else tag


def _parse_kml_coordinates(raw: str) -> list[GeoPoint]:
    points: list[GeoPoint] = []
    for token in raw.strip().split():
        parts = token.split(",")
        if len(parts) >= 2:
            try:
                lon = float(parts[0])
                lat = float(parts[1])
                alt = float(parts[2]) if len(parts) >= 3 and parts[2] else None
            except ValueError:
                continue
            if math.isfinite(lat) and math.isfinite(lon):
                points.append(GeoPoint(lat=lat, lon=lon, alt=alt))
    return points


def load_kml(source: str | Path) -> MissionInput:
    """Parse a KML 2.2 file or XML string into a :class:`MissionInput`.

    The first polygon (or a Placemark explicitly named survey/tarama) becomes ``survey_polygon``;
    remaining polygons become exclusion :class:`PolygonObstacle` items.
    """
    text, stem, _ = _read_text_and_name(source)
    root = ET.fromstring(text)

    doc_name = stem or "kml-mission"
    for elem in root.iter():
        if _local_tag(elem.tag) == "Document":
            for child in elem:
                if _local_tag(child.tag) == "name" and child.text:
                    doc_name = child.text.strip()
                    break
            break

    polygons: list[tuple[str, list[GeoPoint]]] = []
    hole_obstacles: list[PolygonObstacle] = []
    home_pos: GeoPoint | None = None

    for pm in root.iter():
        if _local_tag(pm.tag) != "Placemark":
            continue
        pm_name = ""
        for child in pm:
            if _local_tag(child.tag) == "name" and child.text:
                pm_name = child.text.strip()
                break

        found_poly = False
        for sub in pm.iter():
            tag = _local_tag(sub.tag)
            if tag == "Polygon":
                # Prefer outerBoundaryIs coordinates
                coord_elem = None
                for inner in sub.iter():
                    if _local_tag(inner.tag) == "outerBoundaryIs":
                        for c in inner.iter():
                            if _local_tag(c.tag) == "coordinates":
                                coord_elem = c
                                break
                        break
                if coord_elem is None:
                    for inner in sub.iter():
                        if _local_tag(inner.tag) == "coordinates":
                            coord_elem = inner
                            break
                if coord_elem is not None and coord_elem.text:
                    ring = _strip_closing_vertex(_parse_kml_coordinates(coord_elem.text))
                    if len(ring) >= 3:
                        # Skip effective inset copy if re-importing our own exported KML (any locale)
                        low = pm_name.strip().lower()
                        effective_names = get_effective_survey_area_names()
                        if low in effective_names or any(tok in low for tok in ("effective survey", "etkin tarama")):
                            found_poly = True
                            continue
                        polygons.append((pm_name, ring))
                        found_poly = True
                # Also extract <innerBoundaryIs> holes as exclusion obstacles
                for inner in sub.iter():
                    if _local_tag(inner.tag) == "innerBoundaryIs":
                        for c in inner.iter():
                            if _local_tag(c.tag) == "coordinates" and c.text:
                                hole_ring = _strip_closing_vertex(_parse_kml_coordinates(c.text))
                                if len(hole_ring) >= 3:
                                    hole_obstacles.append(
                                        PolygonObstacle(
                                            vertices=hole_ring,
                                            name=f"KML Hole #{len(hole_obstacles) + 1}",
                                        )
                                    )
            elif tag == "Point" and not found_poly and "home" in pm_name.lower():
                for c in sub.iter():
                    if _local_tag(c.tag) == "coordinates" and c.text:
                        pts = _parse_kml_coordinates(c.text)
                        if pts:
                            home_pos = pts[0]
                            break

    if not polygons:
        raise ValueError("No valid <Polygon> found in KML source.")

    # Choose survey polygon (prefer one matching any localized survey-area name, else first)
    survey_names = get_survey_area_names()
    survey_idx = 0
    for idx, (pname, _) in enumerate(polygons):
        low = pname.strip().lower()
        if low in survey_names or "survey" in low or "tarama" in low:
            survey_idx = idx
            break

    survey_polygon = polygons[survey_idx][1]
    obstacles: list[Obstacle] = []
    for idx, (pname, ring) in enumerate(polygons):
        if idx == survey_idx:
            continue
        obstacles.append(PolygonObstacle(vertices=ring, name=pname or f"KML Obstacle #{len(obstacles) + 1}"))
    obstacles.extend(hole_obstacles)

    options = SurveyOptions(home_position=home_pos, route_approach=home_pos is not None)
    return MissionInput(survey_polygon=survey_polygon, obstacles=obstacles, options=options, name=doc_name)


def load_geojson(source: str | Path | dict[str, Any]) -> MissionInput:
    """Parse a GeoJSON FeatureCollection, Feature, or Polygon into a :class:`MissionInput`."""
    name = "geojson-mission"
    if isinstance(source, dict):
        data = source
    else:
        text, stem, _ = _read_text_and_name(source)
        if stem:
            name = stem
        data = json.loads(text)

    features: list[dict[str, Any]]
    gtype = data.get("type")
    if gtype == "FeatureCollection":
        features = list(data.get("features") or [])
    elif gtype == "Feature":
        features = [data]
    elif gtype in ("Polygon", "MultiPolygon"):
        features = [{"type": "Feature", "properties": {"role": "surveyArea"}, "geometry": data}]
    else:
        raise ValueError(f"Unsupported GeoJSON type: {gtype!r}")

    survey_polygon: list[GeoPoint] = []
    obstacles: list[Obstacle] = []
    home_pos: GeoPoint | None = None
    untagged_polygons: list[tuple[str, list[GeoPoint], list[list[GeoPoint]]]] = []

    for feat in features:
        props = feat.get("properties") or {}
        geom = feat.get("geometry") or {}
        role = str(props.get("role") or "").lower()
        gt = geom.get("type")
        coords = geom.get("coordinates")

        if role == "effectivesurveyarea":
            continue

        if role == "home" and gt == "Point" and coords and len(coords) >= 2:
            home_pos = GeoPoint(lat=float(coords[1]), lon=float(coords[0]))
            continue

        if role == "obstacle" and props.get("type") == "circle" and gt == "Point" and coords and props.get("radius"):
            obstacles.append(
                CircleObstacle(
                    center=GeoPoint(lat=float(coords[1]), lon=float(coords[0])),
                    radius=float(props["radius"]),
                    name=str(props.get("name") or f"Obstacle #{len(obstacles) + 1}"),
                    inclusion=bool(props.get("inclusion", False)),
                )
            )
            continue

        poly_list: list[list[list[float]]] = []
        if gt == "Polygon" and coords and len(coords[0]) >= 3:
            poly_list = [coords]
        elif gt == "MultiPolygon" and coords:
            poly_list = [p for p in coords if p and len(p[0]) >= 3]

        for poly_rings in poly_list:
            ring = _strip_closing_vertex([GeoPoint(lat=float(c[1]), lon=float(c[0])) for c in poly_rings[0]])
            holes = [
                _strip_closing_vertex([GeoPoint(lat=float(c[1]), lon=float(c[0])) for c in hole])
                for hole in poly_rings[1:]
                if len(hole) >= 3
            ]
            if role in ("surveyarea", "survey"):
                survey_polygon = ring
                for hole in holes:
                    if len(hole) >= 3:
                        obstacles.append(PolygonObstacle(vertices=hole, name=f"Hole Obstacle #{len(obstacles) + 1}"))
            elif role in ("obstacle", "exclusion", "fence"):
                obstacles.append(
                    PolygonObstacle(
                        vertices=ring,
                        name=str(props.get("name") or f"Obstacle #{len(obstacles) + 1}"),
                        inclusion=bool(props.get("inclusion", False)),
                    )
                )
            else:
                untagged_polygons.append((str(props.get("name") or ""), ring, holes))

    for pname, ring, holes in untagged_polygons:
        if not survey_polygon:
            survey_polygon = ring
            for hole in holes:
                if len(hole) >= 3:
                    obstacles.append(PolygonObstacle(vertices=hole, name=f"Hole Obstacle #{len(obstacles) + 1}"))
        else:
            obstacles.append(PolygonObstacle(vertices=ring, name=pname or f"Obstacle #{len(obstacles) + 1}"))

    options = SurveyOptions(home_position=home_pos, route_approach=home_pos is not None)
    return MissionInput(survey_polygon=survey_polygon, obstacles=obstacles, options=options, name=name)


def load_waypoints(source: str | Path) -> MissionInput:
    """Parse a MAVLink ``QGC WPL 110`` waypoints file into a :class:`MissionInput`."""
    text, stem, _ = _read_text_and_name(source)
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if not lines or not lines[0].startswith("QGC WPL"):
        raise ValueError("Expected MAVLink 'QGC WPL 110' header on first line.")

    home_pos: GeoPoint | None = None
    waypoints: list[GeoPoint] = []
    altitude = 30.0
    has_rtl = False

    for line in lines[1:]:
        cols = line.split("\t")
        if len(cols) < 11:
            cols = line.split()
        if len(cols) < 11:
            continue
        seq = int(cols[0])
        cmd = int(cols[3])
        lat = float(cols[8])
        lon = float(cols[9])
        alt = float(cols[10])
        if seq == 0 and (lat != 0.0 or lon != 0.0):
            home_pos = GeoPoint(lat=lat, lon=lon, alt=alt)
        elif cmd == 20:
            has_rtl = True
        elif cmd == 16 and (lat != 0.0 or lon != 0.0):
            waypoints.append(GeoPoint(lat=lat, lon=lon, alt=alt))
            if alt > 0:
                altitude = alt

    options = SurveyOptions(
        altitude=altitude,
        home_position=home_pos,
        route_approach=home_pos is not None,
        route_return=has_rtl,
    )
    return MissionInput(survey_polygon=_strip_closing_vertex(waypoints), obstacles=[], options=options, name=stem or "wpl-mission")


def load_mission(source: SourceLike, input_format: str | None = None) -> MissionInput:
    """Load a mission from a ``MissionInput``, file path, raw string, or JSON dict."""
    if isinstance(source, MissionInput):
        return source

    if isinstance(source, dict):
        fmt = normalize_format(input_format) if input_format else ("plan" if source.get("fileType") == "Plan" else "geojson")
        return load_qgc_plan(source) if fmt == "plan" else load_geojson(source)

    text, stem, ext_fmt = _read_text_and_name(source)
    fmt = normalize_format(input_format) if input_format else ext_fmt
    if fmt is None:
        stripped = text.lstrip()
        if stripped.startswith("QGC WPL"):
            fmt = "waypoints"
        elif stripped.startswith("<"):
            fmt = "kml"
        elif stripped.startswith("{"):
            parsed = json.loads(stripped)
            fmt = "plan" if parsed.get("fileType") == "Plan" else "geojson"
        else:
            raise ValueError("Unable to detect input mission format; pass input_format explicitly.")

    if fmt == "plan":
        mission = load_qgc_plan(text)
    elif fmt == "kml":
        mission = load_kml(text)
    elif fmt == "geojson":
        mission = load_geojson(text)
    elif fmt == "waypoints":
        mission = load_waypoints(text)
    else:
        raise ValueError(f"Loading format {fmt!r} is not supported.")

    if stem and mission.name in ("qgc-mission", "kml-mission", "geojson-mission", "wpl-mission"):
        mission.name = stem
    return mission


# =========================================================================
# Exporters
# =========================================================================


def _fmt_kml_coord(coord: GeoPoint, alt: float) -> str:
    return f"{coord.lon:.7f},{coord.lat:.7f},{alt:.2f}"


def export_kml(result: PlanResult, mission: MissionInput) -> str:
    """Export a planned survey mission to KML 2.2 XML."""
    opts = mission.options
    lang = normalize_lang(opts.lang)
    labels = get_kml_labels(lang)
    doc_name = mission.name or labels["defaultName"]
    alt = float(opts.altitude)
    alt_mode = "relativeToGround"
    total_dist = result.stats.total_distance if result.stats else 0.0

    lines: list[str] = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<kml xmlns="http://www.opengis.net/kml/2.2">',
        "  <Document>",
        f"    <name>{xml_escape(doc_name)}</name>",
        f"    <description>{xml_escape(labels['desc'](opts.grid_angle, opts.spacing, opts.clearance, alt, total_dist))}</description>",
        """    <Style id="surveyAreaStyle">
      <LineStyle><color>ffeb9b25</color><width>2.5</width></LineStyle>
      <PolyStyle><color>28eb9b25</color></PolyStyle>
    </Style>
    <Style id="obstacleStyle">
      <LineStyle><color>ff4444ef</color><width>2.5</width></LineStyle>
      <PolyStyle><color>554444ef</color></PolyStyle>
    </Style>
    <Style id="clearanceStyle">
      <LineStyle><color>9900a5ff</color><width>1.5</width></LineStyle>
      <PolyStyle><color>1800a5ff</color></PolyStyle>
    </Style>
    <Style id="flightPathStyle">
      <LineStyle><color>ff24d4ff</color><width>3.5</width></LineStyle>
    </Style>
    <Style id="coverageStyle">
      <LineStyle><color>ff15ccfa</color><width>4</width></LineStyle>
    </Style>
    <Style id="transitStyle">
      <LineStyle><color>fffae538</color><width>2.5</width></LineStyle>
    </Style>
    <Style id="waypointStyle">
      <IconStyle>
        <color>ff15ccfa</color>
        <scale>0.75</scale>
        <Icon><href>http://maps.google.com/mapfiles/kml/paddle/wht-blank.png</href></Icon>
      </IconStyle>
      <LabelStyle><scale>0.8</scale></LabelStyle>
    </Style>
    <Style id="detourWaypointStyle">
      <IconStyle>
        <color>fffae538</color>
        <scale>0.8</scale>
        <Icon><href>http://maps.google.com/mapfiles/kml/paddle/blu-circle.png</href></Icon>
      </IconStyle>
      <LabelStyle><scale>0.8</scale></LabelStyle>
    </Style>""",
    ]

    # 1. Full Flight Path
    if len(result.waypoints) >= 2:
        full_coords: list[str] = []
        if opts.home_position and opts.route_approach and opts.home_position != result.waypoints[0].coord:
            full_coords.append(_fmt_kml_coord(opts.home_position, alt))
        for wp in result.waypoints:
            full_coords.append(_fmt_kml_coord(wp.coord, alt))
        if opts.home_position and opts.route_return and opts.home_position != result.waypoints[-1].coord:
            full_coords.append(_fmt_kml_coord(opts.home_position, alt))
        lines.extend(
            [
                "    <Placemark>",
                f"      <name>{xml_escape(labels['flightPath'])}</name>",
                "      <styleUrl>#flightPathStyle</styleUrl>",
                "      <LineString>",
                "        <tessellate>1</tessellate>",
                f"        <altitudeMode>{alt_mode}</altitudeMode>",
                f"        <coordinates>{' '.join(full_coords)}</coordinates>",
                "      </LineString>",
                "    </Placemark>",
            ]
        )

    # 2. Coverage Transects
    if result.coverage_segments:
        lines.extend(["    <Folder>", f"      <name>{xml_escape(labels['coverageFolder'])}</name>"])
        for idx, (a, b) in enumerate(result.coverage_segments, start=1):
            lines.extend(
                [
                    "      <Placemark>",
                    f"        <name>{xml_escape(labels['transectItem'](idx))}</name>",
                    "        <styleUrl>#coverageStyle</styleUrl>",
                    "        <LineString>",
                    "          <tessellate>1</tessellate>",
                    f"          <altitudeMode>{alt_mode}</altitudeMode>",
                    f"          <coordinates>{_fmt_kml_coord(a, alt)} {_fmt_kml_coord(b, alt)}</coordinates>",
                    "        </LineString>",
                    "      </Placemark>",
                ]
            )
        lines.append("    </Folder>")

    # 3. Transit / Detour Legs
    if result.transit_segments:
        lines.extend(["    <Folder>", f"      <name>{xml_escape(labels['transitFolder'])}</name>"])
        for idx, (a, b) in enumerate(result.transit_segments, start=1):
            lines.extend(
                [
                    "      <Placemark>",
                    f"        <name>{xml_escape(labels['transitItem'](idx))}</name>",
                    "        <styleUrl>#transitStyle</styleUrl>",
                    "        <LineString>",
                    "          <tessellate>1</tessellate>",
                    f"          <altitudeMode>{alt_mode}</altitudeMode>",
                    f"          <coordinates>{_fmt_kml_coord(a, alt)} {_fmt_kml_coord(b, alt)}</coordinates>",
                    "        </LineString>",
                    "      </Placemark>",
                ]
            )
        lines.append("    </Folder>")

    # 4. Numbered Waypoints
    if result.waypoints:
        lines.extend(["    <Folder>", f"      <name>{xml_escape(labels['waypointsFolder'])}</name>"])
        for wp in result.waypoints:
            style_id = "#detourWaypointStyle" if wp.coord_type == CoordType.INTERIOR else "#waypointStyle"
            lines.extend(
                [
                    "      <Placemark>",
                    f"        <name>WP {wp.seq}</name>",
                    f"        <description>{xml_escape(coord_type_label(wp.coord_type, lang))}</description>",
                    f"        <styleUrl>{style_id}</styleUrl>",
                    "        <Point>",
                    f"          <altitudeMode>{alt_mode}</altitudeMode>",
                    f"          <coordinates>{_fmt_kml_coord(wp.coord, alt)}</coordinates>",
                    "        </Point>",
                    "      </Placemark>",
                ]
            )
        lines.append("    </Folder>")

    # 5. Survey Area Polygon (+ effective inset boundary if adjusted)
    if len(mission.survey_polygon) >= 3:
        closed = " ".join(_fmt_kml_coord(c, 0.0) for c in [*mission.survey_polygon, mission.survey_polygon[0]])
        lines.extend(
            [
                "    <Placemark>",
                f"      <name>{xml_escape(labels['surveyArea'])}</name>",
                "      <styleUrl>#surveyAreaStyle</styleUrl>",
                "      <Polygon>",
                "        <tessellate>1</tessellate>",
                "        <outerBoundaryIs><LinearRing>",
                f"          <coordinates>{closed}</coordinates>",
                "        </LinearRing></outerBoundaryIs>",
                "      </Polygon>",
                "    </Placemark>",
            ]
        )

    if result.boundary_adjusted and result.effective_survey_rings:
        for ring in result.effective_survey_rings:
            if len(ring) < 3:
                continue
            closed = " ".join(_fmt_kml_coord(c, 0.0) for c in [*ring, ring[0]])
            lines.extend(
                [
                    "    <Placemark>",
                    f"      <name>{xml_escape(labels['effectiveSurveyArea'])}</name>",
                    "      <styleUrl>#clearanceStyle</styleUrl>",
                    "      <Polygon>",
                    "        <tessellate>1</tessellate>",
                    "        <outerBoundaryIs><LinearRing>",
                    f"          <coordinates>{closed}</coordinates>",
                    "        </LinearRing></outerBoundaryIs>",
                    "      </Polygon>",
                    "    </Placemark>",
                ]
            )

    # 6. Obstacles
    if mission.obstacles:
        lines.extend(["    <Folder>", f"      <name>{xml_escape(labels['obstaclesFolder'])}</name>"])
        for idx, obs in enumerate(mission.obstacles, start=1):
            ring: list[GeoPoint] | None = None
            if isinstance(obs, PolygonObstacle) and len(obs.vertices) >= 3:
                ring = [*obs.vertices, obs.vertices[0]]
            elif isinstance(obs, CircleObstacle) and obs.radius > 0:
                ring = circle_to_geo_ring(obs.center, obs.radius, 36)
            if not ring:
                continue
            obs_name = obs.name or labels["obstacleItem"](idx)
            coords_str = " ".join(_fmt_kml_coord(c, 0.0) for c in ring)
            lines.extend(
                [
                    "      <Placemark>",
                    f"        <name>{xml_escape(obs_name)}</name>",
                    "        <styleUrl>#obstacleStyle</styleUrl>",
                    "        <Polygon>",
                    "          <tessellate>1</tessellate>",
                    "          <outerBoundaryIs><LinearRing>",
                    f"            <coordinates>{coords_str}</coordinates>",
                    "          </LinearRing></outerBoundaryIs>",
                    "        </Polygon>",
                    "      </Placemark>",
                ]
            )
        lines.append("    </Folder>")

    lines.extend(["  </Document>", "</kml>"])
    return "\n".join(lines)


def export_qgc_plan(result: PlanResult, mission: MissionInput) -> str:
    """Export a planned mission to QGroundControl ``.plan`` JSON format."""
    opts = mission.options
    alt = float(opts.altitude)
    items: list[dict[str, Any]] = []
    do_jump_id = 1
    trigger_active = False
    trigger_dist = max(0.0, float(opts.trigger_distance or 0.0))

    def add_wp(coord: GeoPoint, hold_sec: float = 0.0) -> None:
        nonlocal do_jump_id
        items.append(
            {
                "AMSLAltAboveTerrain": None,
                "Altitude": alt,
                "AltitudeMode": 1,
                "autoContinue": True,
                "command": 16,  # MAV_CMD_NAV_WAYPOINT
                "doJumpId": do_jump_id,
                "frame": 3,  # MAV_FRAME_GLOBAL_RELATIVE_ALT
                "params": [hold_sec, 0, 0, None, coord.lat, coord.lon, alt],
                "type": "SimpleItem",
            }
        )
        do_jump_id += 1

    def add_trigger_dist(dist: float) -> None:
        nonlocal do_jump_id
        items.append(
            {
                "autoContinue": True,
                "command": 206,  # MAV_CMD_DO_SET_CAM_TRIGG_DIST
                "doJumpId": do_jump_id,
                "frame": 2,
                "params": [dist, 0, 1, 0, 0, 0, 0],
                "type": "SimpleItem",
            }
        )
        do_jump_id += 1

    for wp in result.waypoints:
        is_hold = opts.hover_and_capture and wp.coord_type in (
            CoordType.SURVEY_ENTRY,
            CoordType.SURVEY_EXIT,
            CoordType.INTERIOR_HOVER_TRIGGER,
        )
        add_wp(wp.coord, 1.0 if is_hold else 0.0)
        if not opts.hover_and_capture and trigger_dist > 0.0:
            if wp.coord_type == CoordType.SURVEY_ENTRY and not trigger_active:
                add_trigger_dist(trigger_dist)
                trigger_active = True
            elif wp.coord_type == CoordType.SURVEY_EXIT and trigger_active:
                add_trigger_dist(0.0)
                trigger_active = False

    if trigger_active:
        add_trigger_dist(0.0)

    if opts.home_position is not None and opts.route_return:
        items.append(
            {
                "autoContinue": True,
                "command": 20,  # MAV_CMD_NAV_RETURN_TO_LAUNCH
                "doJumpId": do_jump_id,
                "frame": 2,
                "params": [0, 0, 0, 0, 0, 0, 0],
                "type": "SimpleItem",
            }
        )

    fence_polygons = [
        {
            "inclusion": bool(o.inclusion),
            "polygon": [[c.lat, c.lon] for c in o.vertices],
            "version": 1,
        }
        for o in mission.obstacles
        if isinstance(o, PolygonObstacle) and len(o.vertices) >= 3
    ]
    fence_circles = [
        {
            "circle": {"center": [o.center.lat, o.center.lon], "radius": o.radius},
            "inclusion": bool(o.inclusion),
            "version": 1,
        }
        for o in mission.obstacles
        if isinstance(o, CircleObstacle) and o.radius > 0
    ]

    home = opts.home_position or (mission.survey_polygon[0] if mission.survey_polygon else GeoPoint(0.0, 0.0))
    payload = {
        "fileType": "Plan",
        "geoFence": {"circles": fence_circles, "polygons": fence_polygons, "version": 2},
        "groundStation": "survey-obstacle-planner",
        "mission": {
            "cruiseSpeed": float(opts.speed),
            "firmwareType": 12,
            "globalPlanAltitudeMode": 1,
            "hoverSpeed": float(opts.speed),
            "items": items,
            "plannedHomePosition": [home.lat, home.lon, alt],
            "vehicleType": 2,
            "version": 2,
        },
        "rallyPoints": {"points": [], "version": 2},
        "version": 1,
    }
    return json.dumps(payload, indent=2)


def export_waypoints(result: PlanResult, mission: MissionInput) -> str:
    """Export a planned mission in MAVLink ``QGC WPL 110`` format (ArduPilot Mission Planner / PX4)."""
    opts = mission.options
    alt = float(opts.altitude)
    home = opts.home_position or (result.waypoints[0].coord if result.waypoints else GeoPoint(0.0, 0.0))
    lines = ["QGC WPL 110"]
    seq = 0

    # Seq 0: Home position (frame 0 = MAV_FRAME_GLOBAL)
    lines.append(f"{seq}\t1\t0\t16\t0\t0\t0\t0\t{home.lat:.7f}\t{home.lon:.7f}\t{alt:.2f}\t1")
    seq += 1

    trigger_active = False
    trigger_dist = max(0.0, float(opts.trigger_distance or 0.0))

    for wp in result.waypoints:
        hold = (
            1.0
            if opts.hover_and_capture
            and wp.coord_type in (CoordType.SURVEY_ENTRY, CoordType.SURVEY_EXIT, CoordType.INTERIOR_HOVER_TRIGGER)
            else 0.0
        )
        lines.append(
            f"{seq}\t0\t3\t16\t{hold:.1f}\t0\t0\t0\t{wp.coord.lat:.7f}\t{wp.coord.lon:.7f}\t{wp.altitude:.2f}\t1"
        )
        seq += 1

        if not opts.hover_and_capture and trigger_dist > 0.0:
            if wp.coord_type == CoordType.SURVEY_ENTRY and not trigger_active:
                lines.append(f"{seq}\t0\t2\t206\t{trigger_dist:.2f}\t0\t1\t0\t0\t0\t0\t1")
                seq += 1
                trigger_active = True
            elif wp.coord_type == CoordType.SURVEY_EXIT and trigger_active:
                lines.append(f"{seq}\t0\t2\t206\t0\t0\t1\t0\t0\t0\t0\t1")
                seq += 1
                trigger_active = False

    if trigger_active:
        lines.append(f"{seq}\t0\t2\t206\t0\t0\t1\t0\t0\t0\t0\t1")
        seq += 1

    if opts.home_position is not None and opts.route_return:
        lines.append(f"{seq}\t0\t2\t20\t0\t0\t0\t0\t0\t0\t0\t1")

    return "\n".join(lines) + "\n"


def export_geojson(result: PlanResult, mission: MissionInput) -> str:
    """Export a planned mission to RFC 7946 GeoJSON FeatureCollection."""
    opts = mission.options
    features: list[dict[str, Any]] = []

    if len(mission.survey_polygon) >= 3:
        features.append(
            {
                "type": "Feature",
                "properties": {"role": "surveyArea"},
                "geometry": {
                    "type": "Polygon",
                    "coordinates": [[[c.lon, c.lat] for c in [*mission.survey_polygon, mission.survey_polygon[0]]]],
                },
            }
        )

    if result.boundary_adjusted and result.effective_survey_rings:
        for ring in result.effective_survey_rings:
            if len(ring) >= 3:
                features.append(
                    {
                        "type": "Feature",
                        "properties": {"role": "effectiveSurveyArea"},
                        "geometry": {
                            "type": "Polygon",
                            "coordinates": [[[c.lon, c.lat] for c in [*ring, ring[0]]]],
                        },
                    }
                )

    for idx, obs in enumerate(mission.obstacles, start=1):
        if isinstance(obs, PolygonObstacle) and len(obs.vertices) >= 3:
            ring = [*obs.vertices, obs.vertices[0]]
            features.append(
                {
                    "type": "Feature",
                    "properties": {
                        "role": "obstacle",
                        "type": "polygon",
                        "name": obs.name or f"Obstacle #{idx}",
                        "inclusion": obs.inclusion,
                    },
                    "geometry": {"type": "Polygon", "coordinates": [[[c.lon, c.lat] for c in ring]]},
                }
            )
        elif isinstance(obs, CircleObstacle) and obs.radius > 0:
            ring = circle_to_geo_ring(obs.center, obs.radius, 36)
            features.append(
                {
                    "type": "Feature",
                    "properties": {
                        "role": "obstacle",
                        "type": "circle",
                        "name": obs.name or f"Obstacle #{idx}",
                        "radius": obs.radius,
                        "inclusion": obs.inclusion,
                    },
                    "geometry": {"type": "Polygon", "coordinates": [[[c.lon, c.lat] for c in ring]]},
                }
            )

    if opts.home_position is not None:
        features.append(
            {
                "type": "Feature",
                "properties": {"role": "home"},
                "geometry": {"type": "Point", "coordinates": [opts.home_position.lon, opts.home_position.lat]},
            }
        )

    if len(result.waypoints) >= 2:
        stats_dict = (
            {
                "totalDistance": result.stats.total_distance,
                "coverageDistance": result.stats.coverage_distance,
                "transitDistance": result.stats.transit_distance,
                "transectCount": result.stats.transect_count,
                "waypointCount": result.stats.waypoint_count,
                "savedBy2Opt": result.stats.saved_by_2opt,
            }
            if result.stats
            else {}
        )
        features.append(
            {
                "type": "Feature",
                "properties": {
                    "role": "flightPath",
                    "altitude": float(opts.altitude),
                    "gridAngle": float(opts.grid_angle),
                    "autoOptimized": bool(result.auto_optimized),
                    **stats_dict,
                },
                "geometry": {
                    "type": "LineString",
                    "coordinates": [[wp.coord.lon, wp.coord.lat, wp.altitude] for wp in result.waypoints],
                },
            }
        )
        for wp in result.waypoints:
            features.append(
                {
                    "type": "Feature",
                    "properties": {"role": "waypoint", "seq": wp.seq, "coordType": wp.coord_type.value},
                    "geometry": {"type": "Point", "coordinates": [wp.coord.lon, wp.coord.lat, wp.altitude]},
                }
            )

    return json.dumps({"type": "FeatureCollection", "features": features}, indent=2)


def export_gpx(result: PlanResult, mission: MissionInput) -> str:
    """Export a planned mission to GPX 1.1 XML (route + track + numbered waypoints)."""
    doc_name = mission.name or "survey-route"
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<gpx version="1.1" creator="survey-obstacle-planner" xmlns="http://www.topografix.com/GPX/1/1">',
        f"  <metadata><name>{xml_escape(doc_name)}</name></metadata>",
    ]
    for wp in result.waypoints:
        lines.extend(
            [
                f'  <wpt lat="{wp.coord.lat:.7f}" lon="{wp.coord.lon:.7f}">',
                f"    <ele>{wp.altitude:.2f}</ele>",
                f"    <name>WP {wp.seq}</name>",
                f"    <type>{xml_escape(wp.coord_type.value)}</type>",
                "  </wpt>",
            ]
        )
    if len(result.waypoints) >= 2:
        lines.append("  <rte>")
        lines.append(f"    <name>{xml_escape(doc_name)}</name>")
        for wp in result.waypoints:
            lines.append(
                f'    <rtept lat="{wp.coord.lat:.7f}" lon="{wp.coord.lon:.7f}">'
                f"<ele>{wp.altitude:.2f}</ele><name>WP {wp.seq}</name></rtept>"
            )
        lines.append("  </rte>")
    lines.append("</gpx>")
    return "\n".join(lines) + "\n"


def export_csv(result: PlanResult, mission: MissionInput) -> str:
    """Export planned waypoints as RFC 4180 CSV."""
    _ = mission
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(["seq", "lat", "lon", "altitude_m", "coord_type", "transect_index"])
    for wp in result.waypoints:
        writer.writerow(
            [
                wp.seq,
                f"{wp.coord.lat:.7f}",
                f"{wp.coord.lon:.7f}",
                f"{wp.altitude:.2f}",
                wp.coord_type.value,
                wp.transect_index,
            ]
        )
    return buf.getvalue()


def build_dji_wpml_documents(
    result: PlanResult,
    mission: MissionInput,
    *,
    drone_profile: str = "mavic3e",
    gimbal_pitch_deg: float = -90.0,
    battery_missions: list[BatteryMissionPart] | None = None,
) -> tuple[str, str]:
    """Build DJI Pilot 2 WPML 1.0.2 ``(template.kml, waylines.wpml)`` XML documents."""
    profile = DJI_DRONE_PROFILES.get(drone_profile, DJI_DRONE_PROFILES["mavic3e"])
    opts = mission.options
    alt = max(2.0, float(opts.altitude))
    speed = max(1.0, min(15.0, float(opts.speed)))
    trigger_dist = max(0.0, float(opts.trigger_distance))
    hover_mode = bool(opts.hover_and_capture)
    now_ms = int(time.time() * 1000)

    wayline_sets: list[list[PlannedWaypoint]] = (
        [part.waypoints for part in battery_missions]
        if battery_missions
        else [result.waypoints]
    )
    valid_sets = [wps for wps in wayline_sets if len(wps) >= 2]
    if not valid_sets:
        raise ValueError("Cannot export DJI KMZ: mission needs at least 2 waypoints.")

    mission_config_xml = "\n".join(
        [
            "    <wpml:missionConfig>",
            "      <wpml:flyToWaylineMode>safely</wpml:flyToWaylineMode>",
            "      <wpml:finishAction>goHome</wpml:finishAction>",
            "      <wpml:exitOnRCLost>executeLostAction</wpml:exitOnRCLost>",
            "      <wpml:executeRCLostAction>goBack</wpml:executeRCLostAction>",
            f"      <wpml:takeOffSecurityHeight>{max(20, round(alt))}</wpml:takeOffSecurityHeight>",
            f"      <wpml:globalTransitionalSpeed>{min(15.0, max(speed, 8.0)):.1f}</wpml:globalTransitionalSpeed>",
            "      <wpml:droneInfo>",
            f"        <wpml:droneEnumValue>{profile.drone_enum_value}</wpml:droneEnumValue>",
            f"        <wpml:droneSubEnumValue>{profile.drone_sub_enum_value}</wpml:droneSubEnumValue>",
            "      </wpml:droneInfo>",
            "      <wpml:payloadInfo>",
            f"        <wpml:payloadEnumValue>{profile.payload_enum_value}</wpml:payloadEnumValue>",
            "        <wpml:payloadSubEnumValue>0</wpml:payloadSubEnumValue>",
            f"        <wpml:payloadPositionIndex>{profile.payload_position_index}</wpml:payloadPositionIndex>",
            "      </wpml:payloadInfo>",
            "    </wpml:missionConfig>",
        ]
    )

    def _build_action_groups(waypoints: list[PlannedWaypoint]) -> dict[int, list[str]]:
        by_idx: dict[int, list[str]] = {}
        group_id = 0

        def push_group(idx: int, xml_str: str) -> None:
            by_idx.setdefault(idx, []).append(xml_str)

        push_group(
            0,
            "\n".join(
                [
                    "        <wpml:actionGroup>",
                    f"          <wpml:actionGroupId>{group_id}</wpml:actionGroupId>",
                    "          <wpml:actionGroupStartIndex>0</wpml:actionGroupStartIndex>",
                    "          <wpml:actionGroupEndIndex>0</wpml:actionGroupEndIndex>",
                    "          <wpml:actionGroupMode>sequence</wpml:actionGroupMode>",
                    "          <wpml:actionTrigger>",
                    "            <wpml:actionTriggerType>reachPoint</wpml:actionTriggerType>",
                    "          </wpml:actionTrigger>",
                    "          <wpml:action>",
                    "            <wpml:actionId>0</wpml:actionId>",
                    "            <wpml:actionActuatorFunc>gimbalRotate</wpml:actionActuatorFunc>",
                    "            <wpml:actionActuatorFuncParam>",
                    "              <wpml:gimbalHeadingYawBase>north</wpml:gimbalHeadingYawBase>",
                    "              <wpml:gimbalRotateMode>absoluteAngle</wpml:gimbalRotateMode>",
                    "              <wpml:gimbalPitchRotateEnable>1</wpml:gimbalPitchRotateEnable>",
                    f"              <wpml:gimbalPitchRotateAngle>{float(gimbal_pitch_deg):.1f}</wpml:gimbalPitchRotateAngle>",
                    "              <wpml:gimbalRollRotateEnable>0</wpml:gimbalRollRotateEnable>",
                    "              <wpml:gimbalRollRotateAngle>0</wpml:gimbalRollRotateAngle>",
                    "              <wpml:gimbalYawRotateEnable>0</wpml:gimbalYawRotateEnable>",
                    "              <wpml:gimbalYawRotateAngle>0</wpml:gimbalYawRotateAngle>",
                    "              <wpml:gimbalRotateTimeEnable>0</wpml:gimbalRotateTimeEnable>",
                    "              <wpml:gimbalRotateTime>0</wpml:gimbalRotateTime>",
                    f"              <wpml:payloadPositionIndex>{profile.payload_position_index}</wpml:payloadPositionIndex>",
                    "            </wpml:actionActuatorFuncParam>",
                    "          </wpml:action>",
                    "        </wpml:actionGroup>",
                ]
            ),
        )
        group_id += 1

        if hover_mode:
            for i, wp in enumerate(waypoints):
                if wp.coord_type in (
                    CoordType.SURVEY_ENTRY,
                    CoordType.INTERIOR_HOVER_TRIGGER,
                    CoordType.SURVEY_EXIT,
                ):
                    push_group(
                        i,
                        "\n".join(
                            [
                                "        <wpml:actionGroup>",
                                f"          <wpml:actionGroupId>{group_id}</wpml:actionGroupId>",
                                f"          <wpml:actionGroupStartIndex>{i}</wpml:actionGroupStartIndex>",
                                f"          <wpml:actionGroupEndIndex>{i}</wpml:actionGroupEndIndex>",
                                "          <wpml:actionGroupMode>sequence</wpml:actionGroupMode>",
                                "          <wpml:actionTrigger>",
                                "            <wpml:actionTriggerType>reachPoint</wpml:actionTriggerType>",
                                "          </wpml:actionTrigger>",
                                "          <wpml:action>",
                                "            <wpml:actionId>0</wpml:actionId>",
                                "            <wpml:actionActuatorFunc>takePhoto</wpml:actionActuatorFunc>",
                                "            <wpml:actionActuatorFuncParam>",
                                f"              <wpml:payloadPositionIndex>{profile.payload_position_index}</wpml:payloadPositionIndex>",
                                "              <wpml:useGlobalPayloadLensIndex>0</wpml:useGlobalPayloadLensIndex>",
                                "            </wpml:actionActuatorFuncParam>",
                                "          </wpml:action>",
                                "        </wpml:actionGroup>",
                            ]
                        ),
                    )
                    group_id += 1
        elif trigger_dist > 0.0:
            entry_idx = -1
            for i, wp in enumerate(waypoints):
                if wp.coord_type == CoordType.SURVEY_ENTRY:
                    entry_idx = i
                elif wp.coord_type == CoordType.SURVEY_EXIT and entry_idx >= 0 and i > entry_idx:
                    push_group(
                        entry_idx,
                        "\n".join(
                            [
                                "        <wpml:actionGroup>",
                                f"          <wpml:actionGroupId>{group_id}</wpml:actionGroupId>",
                                f"          <wpml:actionGroupStartIndex>{entry_idx}</wpml:actionGroupStartIndex>",
                                f"          <wpml:actionGroupEndIndex>{i}</wpml:actionGroupEndIndex>",
                                "          <wpml:actionGroupMode>sequence</wpml:actionGroupMode>",
                                "          <wpml:actionTrigger>",
                                "            <wpml:actionTriggerType>multipleDistance</wpml:actionTriggerType>",
                                f"            <wpml:actionTriggerParam>{trigger_dist:.1f}</wpml:actionTriggerParam>",
                                "          </wpml:actionTrigger>",
                                "          <wpml:action>",
                                "            <wpml:actionId>0</wpml:actionId>",
                                "            <wpml:actionActuatorFunc>takePhoto</wpml:actionActuatorFunc>",
                                "            <wpml:actionActuatorFuncParam>",
                                f"              <wpml:payloadPositionIndex>{profile.payload_position_index}</wpml:payloadPositionIndex>",
                                "              <wpml:useGlobalPayloadLensIndex>0</wpml:useGlobalPayloadLensIndex>",
                                "            </wpml:actionActuatorFuncParam>",
                                "          </wpml:action>",
                                "        </wpml:actionGroup>",
                            ]
                        ),
                    )
                    group_id += 1
                    entry_idx = -1
        return by_idx

    def _build_placemarks(waypoints: list[PlannedWaypoint], *, is_wayline: bool) -> str:
        actions = _build_action_groups(waypoints)
        chunks: list[str] = []
        for idx, wp in enumerate(waypoints):
            wp_alt = float(wp.altitude) if math.isfinite(wp.altitude) else alt
            height_xml = (
                f"        <wpml:executeHeight>{wp_alt:.2f}</wpml:executeHeight>"
                if is_wayline
                else (
                    f"        <wpml:ellipsoidHeight>{wp_alt:.2f}</wpml:ellipsoidHeight>\n"
                    f"        <wpml:height>{wp_alt:.2f}</wpml:height>"
                )
            )
            chunks.append(
                "\n".join(
                    [
                        "      <Placemark>",
                        "        <Point>",
                        f"          <coordinates>{wp.coord.lon:.7f},{wp.coord.lat:.7f}</coordinates>",
                        "        </Point>",
                        f"        <wpml:index>{idx}</wpml:index>",
                        height_xml,
                        f"        <wpml:waypointSpeed>{speed:.1f}</wpml:waypointSpeed>",
                        "        <wpml:waypointHeadingParam>",
                        "          <wpml:waypointHeadingMode>followWayline</wpml:waypointHeadingMode>",
                        "          <wpml:waypointHeadingAngle>0</wpml:waypointHeadingAngle>",
                        "          <wpml:waypointPoiPoint>0.000000,0.000000,0.000000</wpml:waypointPoiPoint>",
                        "          <wpml:waypointHeadingAngleEnable>0</wpml:waypointHeadingAngleEnable>",
                        "          <wpml:waypointHeadingPathMode>followBadArc</wpml:waypointHeadingPathMode>",
                        "        </wpml:waypointHeadingParam>",
                        "        <wpml:waypointTurnParam>",
                        "          <wpml:waypointTurnMode>toPointAndStopWithDiscontinuityCurvature</wpml:waypointTurnMode>",
                        "          <wpml:waypointTurnDampingDist>0</wpml:waypointTurnDampingDist>",
                        "        </wpml:waypointTurnParam>",
                        "        <wpml:useStraightLine>1</wpml:useStraightLine>",
                        *actions.get(idx, []),
                        "      </Placemark>",
                    ]
                )
            )
        return "\n".join(chunks)

    template_folders: list[str] = []
    wayline_folders: list[str] = []
    for f_idx, wps in enumerate(valid_sets):
        dist_m = sum(geo_distance(wps[i - 1].coord, wps[i].coord) for i in range(1, len(wps)))
        dur_sec = dist_m / speed
        template_folders.append(
            "\n".join(
                [
                    "    <Folder>",
                    "      <wpml:templateType>waypoint</wpml:templateType>",
                    f"      <wpml:templateId>{f_idx}</wpml:templateId>",
                    "      <wpml:waylineCoordinateSysParam>",
                    "        <wpml:coordinateMode>WGS84</wpml:coordinateMode>",
                    "        <wpml:heightMode>relativeToStartPoint</wpml:heightMode>",
                    "        <wpml:positioningType>GPS</wpml:positioningType>",
                    "      </wpml:waylineCoordinateSysParam>",
                    f"      <wpml:autoFlightSpeed>{speed:.1f}</wpml:autoFlightSpeed>",
                    f"      <wpml:globalHeight>{alt:.2f}</wpml:globalHeight>",
                    "      <wpml:caliFlightEnable>0</wpml:caliFlightEnable>",
                    "      <wpml:gimbalPitchMode>usePointSetting</wpml:gimbalPitchMode>",
                    "      <wpml:globalWaypointHeadingParam>",
                    "        <wpml:waypointHeadingMode>followWayline</wpml:waypointHeadingMode>",
                    "        <wpml:waypointHeadingAngle>0</wpml:waypointHeadingAngle>",
                    "        <wpml:waypointPoiPoint>0.000000,0.000000,0.000000</wpml:waypointPoiPoint>",
                    "        <wpml:waypointHeadingPathMode>followBadArc</wpml:waypointHeadingPathMode>",
                    "      </wpml:globalWaypointHeadingParam>",
                    "      <wpml:globalWaypointTurnMode>toPointAndStopWithDiscontinuityCurvature</wpml:globalWaypointTurnMode>",
                    "      <wpml:globalUseStraightLine>1</wpml:globalUseStraightLine>",
                    _build_placemarks(wps, is_wayline=False),
                    "    </Folder>",
                ]
            )
        )
        wayline_folders.append(
            "\n".join(
                [
                    "    <Folder>",
                    f"      <wpml:templateId>{f_idx}</wpml:templateId>",
                    "      <wpml:executeHeightMode>relativeToStartPoint</wpml:executeHeightMode>",
                    f"      <wpml:waylineId>{f_idx}</wpml:waylineId>",
                    f"      <wpml:distance>{dist_m:.2f}</wpml:distance>",
                    f"      <wpml:duration>{dur_sec:.1f}</wpml:duration>",
                    f"      <wpml:autoFlightSpeed>{speed:.1f}</wpml:autoFlightSpeed>",
                    _build_placemarks(wps, is_wayline=True),
                    "    </Folder>",
                ]
            )
        )

    template_kml = (
        "\n".join(
            [
                '<?xml version="1.0" encoding="UTF-8"?>',
                '<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="http://www.dji.com/wpmz/1.0.2">',
                "  <Document>",
                "    <wpml:author>survey-obstacle-planner</wpml:author>",
                f"    <wpml:createTime>{now_ms}</wpml:createTime>",
                f"    <wpml:updateTime>{now_ms}</wpml:updateTime>",
                mission_config_xml,
                *template_folders,
                "  </Document>",
                "</kml>",
            ]
        )
        + "\n"
    )
    waylines_wpml = (
        "\n".join(
            [
                '<?xml version="1.0" encoding="UTF-8"?>',
                '<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="http://www.dji.com/wpmz/1.0.2">',
                "  <Document>",
                mission_config_xml,
                *wayline_folders,
                "  </Document>",
                "</kml>",
            ]
        )
        + "\n"
    )
    return template_kml, waylines_wpml


def export_dji_kmz(
    result: PlanResult,
    mission: MissionInput,
    *,
    drone_profile: str = "mavic3e",
    gimbal_pitch_deg: float = -90.0,
    battery_missions: list[BatteryMissionPart] | None = None,
) -> bytes:
    """Export a planned mission to a DJI Pilot 2 WPML 1.0.2 ``.kmz`` archive (bytes)."""
    template_kml, waylines_wpml = build_dji_wpml_documents(
        result,
        mission,
        drone_profile=drone_profile,
        gimbal_pitch_deg=gimbal_pitch_deg,
        battery_missions=battery_missions,
    )
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("wpmz/template.kml", template_kml.encode("utf-8"))
        zf.writestr("wpmz/waylines.wpml", waylines_wpml.encode("utf-8"))
    return buf.getvalue()


def export_mission(
    result: PlanResult,
    mission: MissionInput,
    fmt: str = "kml",
    *,
    drone_profile: str = "mavic3e",
    battery_missions: list[BatteryMissionPart] | None = None,
) -> str | bytes:
    """Export a planned mission to any supported format (plan, kml, kmz, geojson, waypoints, gpx, csv)."""
    norm = normalize_format(fmt)
    if norm == "kml":
        return export_kml(result, mission)
    if norm == "kmz":
        return export_dji_kmz(
            result,
            mission,
            drone_profile=drone_profile,
            battery_missions=battery_missions,
        )
    if norm == "plan":
        return export_qgc_plan(result, mission)
    if norm == "geojson":
        return export_geojson(result, mission)
    if norm == "waypoints":
        return export_waypoints(result, mission)
    if norm == "gpx":
        return export_gpx(result, mission)
    if norm == "csv":
        return export_csv(result, mission)
    raise ValueError(f"Unsupported output format: {fmt!r}")


# =========================================================================
# High-Level Route & Format Conversion API
# =========================================================================


def _apply_option_overrides(base: SurveyOptions, overrides: dict[str, Any]) -> SurveyOptions:
    if not overrides:
        return base
    valid_fields = set(SurveyOptions.__dataclass_fields__.keys())
    unknown = set(overrides.keys()) - valid_fields
    if unknown:
        raise TypeError(f"Unknown SurveyOptions override(s): {', '.join(sorted(unknown))}")
    return replace(base, **overrides)


def route_mission(
    source: SourceLike,
    *,
    input_format: str | None = None,
    output_format: str | None = None,
    output_path: str | Path | None = None,
    auto_optimize: bool | None = None,
    clear_start_vertex: bool = False,
    optimize_entry: bool = True,
    **option_overrides: Any,
) -> RoutedMission:
    """Load a mission in any standard format, route around obstacles, and optionally export/save it.

    Example::

        routed = route_mission(
            "field.plan",
            output_path="safe.kml",
            clearance=2.5,
            auto_optimize=True,
        )
    """
    mission = load_mission(source, input_format=input_format)
    overrides = dict(option_overrides)
    if clear_start_vertex:
        overrides["start_vertex_index"] = None

    use_auto_opt = bool(
        auto_optimize if auto_optimize is not None else overrides.pop("auto_optimize", mission.options.auto_optimize)
    )
    overrides.pop("auto_optimize", None)

    next_opts = _apply_option_overrides(mission.options, overrides)
    next_opts = replace(next_opts, auto_optimize=use_auto_opt)
    mission = MissionInput(
        survey_polygon=mission.survey_polygon,
        obstacles=mission.obstacles,
        options=next_opts,
        name=mission.name,
    )

    optimization: OptimizationResult | None = None
    if use_auto_opt:
        optimization = optimize_survey(
            mission,
            optimize_entry=optimize_entry,
            clear_start_vertex=clear_start_vertex,
        )
        result = optimization.result
        if optimization.ok:
            mission = MissionInput(
                survey_polygon=mission.survey_polygon,
                obstacles=mission.obstacles,
                options=optimization.best_options,
                name=mission.name,
            )
    else:
        result = plan_survey(mission)

    if not result.ok:
        return RoutedMission(
            mission=mission,
            result=result,
            output_format=None,
            content=None,
            optimization=optimization,
        )

    resolved_out: str | None = None
    if output_format is not None:
        resolved_out = normalize_format(output_format)
    elif output_path is not None:
        resolved_out = infer_format_from_path(output_path)

    content = export_mission(result, mission, fmt=resolved_out) if resolved_out else None
    if output_path is not None and content is not None:
        if isinstance(content, bytes):
            Path(output_path).write_bytes(content)
        else:
            Path(output_path).write_text(content, encoding="utf-8")

    return RoutedMission(
        mission=mission,
        result=result,
        output_format=resolved_out,
        content=content,
        optimization=optimization,
    )


def convert_mission(
    source: SourceLike,
    *,
    to_format: str,
    input_format: str | None = None,
    output_path: str | Path | None = None,
    reroute: bool = True,
    auto_optimize: bool | None = None,
    clear_start_vertex: bool = False,
    optimize_entry: bool = True,
    **option_overrides: Any,
) -> str | bytes:
    """Convert a mission between standard formats (QGC .plan, KML, GeoJSON, WPL 110, GPX, CSV).

    When ``reroute=True`` (default), the survey is replanned around all exclusion fences using the
    visibility-graph + Dijkstra + 2-opt planner before exporting.
    When ``auto_optimize=True``, automatically finds the grid angle (and entry corner if unpinned)
    that minimizes total flight distance before exporting.
    When ``reroute=False``, exclusion obstacles are skipped during conversion.
    """
    mission = load_mission(source, input_format=input_format)
    overrides = dict(option_overrides)
    if clear_start_vertex:
        overrides["start_vertex_index"] = None

    use_auto_opt = bool(
        auto_optimize if auto_optimize is not None else overrides.pop("auto_optimize", mission.options.auto_optimize)
    )
    overrides.pop("auto_optimize", None)
    opts = replace(_apply_option_overrides(mission.options, overrides), auto_optimize=use_auto_opt)

    effective_mission = MissionInput(
        survey_polygon=mission.survey_polygon,
        obstacles=mission.obstacles if reroute else [],
        options=opts,
        name=mission.name,
    )
    if use_auto_opt:
        opt = optimize_survey(
            effective_mission,
            optimize_entry=optimize_entry,
            clear_start_vertex=clear_start_vertex,
        )
        result = opt.result
        if opt.ok:
            opts = opt.best_options
    else:
        result = plan_survey(effective_mission)

    if not result.ok:
        raise ValueError(f"Mission planning failed ({result.error_code}): {result.error}")

    # Preserve original obstacles metadata in exported file even if reroute=False
    export_target_mission = MissionInput(
        survey_polygon=mission.survey_polygon,
        obstacles=mission.obstacles,
        options=opts,
        name=mission.name,
    )
    content = export_mission(result, export_target_mission, fmt=to_format)
    if output_path is not None:
        if isinstance(content, bytes):
            Path(output_path).write_bytes(content)
        else:
            Path(output_path).write_text(content, encoding="utf-8")
    return content
