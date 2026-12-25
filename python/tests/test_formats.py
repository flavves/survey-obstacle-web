"""Unit tests for mission format loaders, exporters, converters, and CLI."""

from __future__ import annotations

import csv
import io
import json
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

from survey_obstacle_planner import (
    CircleObstacle,
    GeoPoint,
    LocalProjection,
    MissionInput,
    PolygonObstacle,
    SurveyOptions,
    convert_mission,
    export_kml,
    geo_at_distance_and_azimuth,
    load_geojson,
    load_kml,
    load_mission,
    load_qgc_plan,
    load_waypoints,
    plan_survey,
    route_mission,
)
from survey_obstacle_planner.cli import main as cli_main


def _make_sample_qgc_plan_dict() -> tuple[dict, GeoPoint, tuple[float, float, float, float], GeoPoint]:
    """Build a realistic QGroundControl v5 .plan with Survey ComplexItem + polygon & circle GeoFences."""
    origin = GeoPoint(lat=47.397742, lon=8.545594)
    p0 = origin
    p1 = geo_at_distance_and_azimuth(p0, 140.0, 90.0)
    p2 = geo_at_distance_and_azimuth(p1, 140.0, 180.0)
    p3 = geo_at_distance_and_azimuth(p2, 140.0, 270.0)

    proj = LocalProjection(origin)
    rect = (25.0, -80.0, 40.0, 35.0)
    obs_poly = [
        proj.to_geo((rect[0], rect[1])),
        proj.to_geo((rect[0] + rect[2], rect[1])),
        proj.to_geo((rect[0] + rect[2], rect[1] + rect[3])),
        proj.to_geo((rect[0], rect[1] + rect[3])),
    ]
    circle_center = proj.to_geo((105.0, -70.0))
    home = proj.to_geo((-30.0, -40.0))

    plan_dict = {
        "fileType": "Plan",
        "version": 1,
        "groundStation": "QGroundControl",
        "geoFence": {
            "version": 2,
            "polygons": [
                {
                    "inclusion": False,
                    "polygon": [[c.lat, c.lon] for c in obs_poly],
                    "version": 1,
                }
            ],
            "circles": [
                {
                    "circle": {"center": [circle_center.lat, circle_center.lon], "radius": 14.0},
                    "inclusion": False,
                    "version": 1,
                }
            ],
        },
        "mission": {
            "version": 2,
            "firmwareType": 12,
            "vehicleType": 2,
            "cruiseSpeed": 6.0,
            "hoverSpeed": 5.0,
            "plannedHomePosition": [home.lat, home.lon, 45.0],
            "items": [
                {
                    "type": "ComplexItem",
                    "complexItemType": "survey",
                    "version": 5,
                    "angle": 10.0,
                    "entryLocation": 0,
                    "flyAlternateTransects": False,
                    "polygon": [[c.lat, c.lon] for c in (p0, p1, p2, p3)],
                    "TransectStyleComplexItem": {
                        "TurnAroundDistance": 5.0,
                        "HoverAndCapture": False,
                        "Refly90Degrees": False,
                        "CameraCalc": {
                            "AdjustedFootprintSide": 20.0,
                            "AdjustedFootprintFrontal": 15.0,
                            "DistanceToSurface": 45.0,
                        },
                    },
                },
                {
                    "type": "SimpleItem",
                    "command": 20,  # MAV_CMD_NAV_RETURN_TO_LAUNCH
                    "frame": 2,
                    "autoContinue": True,
                    "params": [0, 0, 0, 0, 0, 0, 0],
                },
            ],
        },
        "rallyPoints": {"points": [], "version": 2},
    }
    return plan_dict, origin, rect, circle_center


def test_load_qgc_plan_parses_survey_fences_and_home() -> None:
    plan_dict, _, _, _ = _make_sample_qgc_plan_dict()
    mission = load_qgc_plan(plan_dict)

    assert len(mission.survey_polygon) == 4
    assert len(mission.obstacles) == 2
    assert isinstance(mission.obstacles[0], PolygonObstacle)
    assert isinstance(mission.obstacles[1], CircleObstacle)
    assert mission.obstacles[1].radius == 14.0
    assert mission.options.grid_angle == 10.0
    assert mission.options.spacing == 20.0
    assert mission.options.altitude == 45.0
    assert mission.options.turnaround_distance == 5.0
    assert mission.options.speed == 6.0
    assert mission.options.home_position is not None
    assert mission.options.route_approach is True
    assert mission.options.route_return is True


def test_route_mission_from_qgc_plan_to_all_supported_outputs(tmp_path: Path) -> None:
    plan_dict, origin, rect, circle_center = _make_sample_qgc_plan_dict()
    plan_file = tmp_path / "field.plan"
    plan_file.write_text(json.dumps(plan_dict), encoding="utf-8")

    # 1. Route and save as QGC .plan
    out_plan = tmp_path / "field_safe.plan"
    routed = route_mission(plan_file, output_path=out_plan, clearance=2.5)
    assert routed.ok is True
    assert routed.output_format == "plan"
    assert out_plan.is_file()
    assert routed.stats is not None and routed.stats.transect_count > 3

    exported_plan = json.loads(out_plan.read_text(encoding="utf-8"))
    assert exported_plan["fileType"] == "Plan"
    nav_items = [it for it in exported_plan["mission"]["items"] if it.get("command") == 16]
    cam_items = [it for it in exported_plan["mission"]["items"] if it.get("command") == 206]
    rtl_items = [it for it in exported_plan["mission"]["items"] if it.get("command") == 20]
    assert len(nav_items) == len(routed.waypoints)
    assert len(cam_items) >= 2  # Camera trigger ON and OFF emitted
    assert cam_items[-1]["params"][0] == 0.0  # Trigger cleanly turned OFF at end
    assert len(rtl_items) == 1
    assert len(exported_plan["geoFence"]["polygons"]) == 1
    assert len(exported_plan["geoFence"]["circles"]) == 1

    # Verify exported NAV waypoints maintain clearance from both fences
    proj = LocalProjection(origin)
    for it in nav_items:
        wp_coord = GeoPoint(lat=it["params"][4], lon=it["params"][5])
        x, y = proj.to_local(wp_coord)
        dx = max(rect[0] - x, x - (rect[0] + rect[2]), 0.0)
        dy = max(rect[1] - y, y - (rect[1] + rect[3]), 0.0)
        assert (dx * dx + dy * dy) ** 0.5 >= 2.4
        cx, cy = proj.to_local(circle_center)
        assert ((x - cx) ** 2 + (y - cy) ** 2) ** 0.5 >= 14.0 + 2.4

    # 2. Export same RoutedMission to KML, GeoJSON, WPL 110, GPX, and CSV
    kml_text = routed.export("kml")
    assert 'xmlns="http://www.opengis.net/kml/2.2"' in kml_text
    assert "<LineString>" in kml_text
    ET.fromstring(kml_text)

    geojson_obj = json.loads(routed.export("geojson"))
    assert geojson_obj["type"] == "FeatureCollection"
    roles = {f["properties"].get("role") for f in geojson_obj["features"]}
    assert {"surveyArea", "obstacle", "home", "flightPath", "waypoint"}.issubset(roles)

    wpl_text = routed.export("waypoints")
    wpl_lines = [line for line in wpl_text.splitlines() if line.strip()]
    assert wpl_lines[0] == "QGC WPL 110"
    assert len(wpl_lines) > len(routed.waypoints)

    gpx_text = routed.export("gpx")
    gpx_root = ET.fromstring(gpx_text)
    assert gpx_root.tag.endswith("gpx")
    assert "<rtept" in gpx_text

    csv_text = routed.export("csv")
    rows = list(csv.DictReader(io.StringIO(csv_text)))
    assert len(rows) == len(routed.waypoints)
    assert rows[0]["seq"] == "1"


def test_convert_mission_reroute_true_vs_false_and_cross_format(tmp_path: Path) -> None:
    plan_dict, _, _, _ = _make_sample_qgc_plan_dict()

    kml_avoid = convert_mission(plan_dict, to_format="kml", reroute=True, clearance=2.0)
    kml_raw = convert_mission(plan_dict, to_format="kml", reroute=False)
    assert kml_avoid != kml_raw
    # Obstacles metadata preserved even when reroute=False
    assert "Fence Polygon #1" in kml_raw

    # Convert KML -> MAVLink WPL 110 -> save to file
    kml_path = tmp_path / "in.kml"
    kml_path.write_text(kml_avoid, encoding="utf-8")
    wpl_path = tmp_path / "out.waypoints"
    wpl_out = convert_mission(kml_path, to_format="wpl", output_path=wpl_path, spacing=22.0)
    assert wpl_path.is_file()
    assert wpl_out.startswith("QGC WPL 110")

    # Reload WPL 110 via load_waypoints
    wpl_mission = load_waypoints(wpl_path)
    assert len(wpl_mission.survey_polygon) >= 3
    assert wpl_mission.options.home_position is not None


def test_kml_roundtrip_and_inner_boundary_holes() -> None:
    origin = GeoPoint(lat=47.397742, lon=8.545594)
    proj = LocalProjection(origin)
    outer = [proj.to_geo((x, y)) for x, y in [(0, 0), (100, 0), (100, -100), (0, -100)]]
    hole = [proj.to_geo((x, y)) for x, y in [(35, -35), (65, -35), (65, -65), (35, -65)]]

    # Export with boundary_inset > 0 (creates Effective Survey Area placemark) & verify reload ignores it in all locales
    for lang in ("en", "tr", "es", "fr", "az", "de"):
        mission = MissionInput(
            survey_polygon=outer,
            obstacles=[PolygonObstacle(vertices=hole, name="Tower")],
            options=SurveyOptions(spacing=20, boundary_inset=5.0, lang=lang),
            name="HoleTest",
        )
        res = plan_survey(mission)
        assert res.ok
        kml = export_kml(res, mission)
        reloaded = load_kml(kml)
        assert len(reloaded.survey_polygon) == 4
        assert len(reloaded.obstacles) == 1  # Effective Survey Area ignored cleanly across all 6 languages!

    # Standard KML <Polygon> with <innerBoundaryIs> hole
    outer_str = " ".join(f"{p.lon:.7f},{p.lat:.7f},0" for p in [*outer, outer[0]])
    hole_str = " ".join(f"{p.lon:.7f},{p.lat:.7f},0" for p in [*hole, hole[0]])
    kml_with_hole = f"""<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>GoogleEarthPolygon</name>
    <Placemark>
      <name>Field</name>
      <Polygon>
        <outerBoundaryIs><LinearRing><coordinates>{outer_str}</coordinates></LinearRing></outerBoundaryIs>
        <innerBoundaryIs><LinearRing><coordinates>{hole_str}</coordinates></LinearRing></innerBoundaryIs>
      </Polygon>
    </Placemark>
  </Document>
</kml>"""
    parsed = load_kml(kml_with_hole)
    assert len(parsed.survey_polygon) == 4
    assert len(parsed.obstacles) == 1
    routed = route_mission(kml_with_hole, output_format="geojson", spacing=15)
    assert routed.ok and routed.result.obstacle_avoidance_active is True


def test_geojson_roundtrip_ignores_effective_area_and_supports_holes() -> None:
    origin = GeoPoint(lat=47.397742, lon=8.545594)
    proj = LocalProjection(origin)
    outer = [proj.to_geo((x, y)) for x, y in [(0, 0), (100, 0), (100, -100), (0, -100)]]
    hole = [proj.to_geo((x, y)) for x, y in [(35, -35), (65, -35), (65, -65), (35, -65)]]

    # Standard GeoJSON Polygon with an interior ring (hole)
    raw_geojson = {
        "type": "Polygon",
        "coordinates": [
            [[p.lon, p.lat] for p in [*outer, outer[0]]],
            [[p.lon, p.lat] for p in [*hole, hole[0]]],
        ],
    }
    loaded = load_geojson(raw_geojson)
    assert len(loaded.survey_polygon) == 4
    assert len(loaded.obstacles) == 1

    # Export with boundary_inset -> GeoJSON contains effectiveSurveyArea -> reload ignores it
    routed = route_mission(raw_geojson, output_format="geojson", spacing=20, boundary_inset=5.0)
    assert routed.ok and routed.content is not None
    reloaded = load_mission(routed.content)
    assert len(reloaded.survey_polygon) == 4
    assert len(reloaded.obstacles) == 1


def test_cli_route_and_convert(tmp_path: Path, capsys) -> None:
    plan_dict, _, _, _ = _make_sample_qgc_plan_dict()
    in_plan = tmp_path / "input.plan"
    in_plan.write_text(json.dumps(plan_dict), encoding="utf-8")

    out_kml = tmp_path / "safe.kml"
    rc = cli_main(["route", str(in_plan), "-o", str(out_kml), "--clearance", "2.5", "--spacing", "20"])
    assert rc == 0
    assert out_kml.is_file()
    stdout = capsys.readouterr().out
    assert "Saved" in stdout

    out_free = tmp_path / "free.plan"
    assert cli_main(["route", str(in_plan), "-o", str(out_free), "--spacing", "20", "--free-endpoints"]) == 0
    expected = route_mission(in_plan, spacing=20, free_endpoints=True)
    assert expected.ok
    assert f"{expected.stats.total_distance:.1f} m total" in capsys.readouterr().out

    out_gpx = tmp_path / "converted.gpx"
    rc2 = cli_main(["convert", str(in_plan), "-o", str(out_gpx), "--to", "gpx"])
    assert rc2 == 0
    assert out_gpx.is_file()
    assert "<gpx" in out_gpx.read_text(encoding="utf-8")

    # Missing file returns non-zero error exit code
    rc_err = cli_main(["route", str(tmp_path / "does_not_exist.plan"), "--to", "kml"])
    assert rc_err == 1


def test_routed_mission_auto_optimize_passive_on_edit_and_clear_start_vertex(tmp_path: Path) -> None:
    plan_dict, _, _, _ = _make_sample_qgc_plan_dict()
    in_plan = tmp_path / "field.plan"
    in_plan.write_text(json.dumps(plan_dict), encoding="utf-8")

    # 1. Start with auto_optimize=True -> active optimal route
    routed = route_mission(in_plan, output_format="geojson", auto_optimize=True)
    assert routed.ok is True
    assert routed.auto_optimized is True
    assert routed.optimal_angle is not None
    assert routed.optimization is not None and routed.optimization.evaluated_candidates >= 15
    assert routed.content is not None
    gj = json.loads(routed.content)
    fp = next(f for f in gj["features"] if f["properties"].get("role") == "flightPath")
    assert fp["properties"]["autoOptimized"] is True
    assert fp["properties"]["gridAngle"] == routed.optimal_angle

    # 2. User modifies a parameter -> auto_optimized automatically drops to False
    edited = routed.with_options(grid_angle=35.0)
    assert edited.ok is True
    assert edited.auto_optimized is False
    assert edited.mission.options.grid_angle == 35.0

    # 3. Calling .optimize() restores the optimal angle and returns auto_optimized to True
    restored = edited.optimize()
    assert restored.ok is True
    assert restored.auto_optimized is True
    assert restored.stats is not None and edited.stats is not None
    assert restored.stats.total_distance <= edited.stats.total_distance + 1e-4

    # 4. Pin start corner, adjust single corner offset, then clear start corner selection
    pinned = restored.set_start_vertex(2).set_vertex_offset(0, 6.0)
    assert pinned.ok is True
    assert pinned.auto_optimized is False
    assert pinned.result.start_vertex_index == 2
    assert pinned.mission.options.vertex_offsets[0] == 6.0

    cleared = pinned.clear_start_vertex().reset_vertex_offsets()
    assert cleared.ok is True
    assert cleared.result.start_vertex_index is None
    assert cleared.mission.options.vertex_offsets == []

    # 5. CLI supports --auto-optimize, --clear-start-vertex, --vertex-offsets
    out_opt_kml = tmp_path / "opt.kml"
    rc = cli_main(
        [
            "route",
            str(in_plan),
            "-o",
            str(out_opt_kml),
            "--auto-optimize",
            "--clear-start-vertex",
            "--vertex-offsets",
            "4,0,0,0",
        ]
    )
    assert rc == 0
    assert out_opt_kml.is_file()
    assert "<kml" in out_opt_kml.read_text(encoding="utf-8")


def test_dji_kmz_export_multi_battery_and_cli(tmp_path: Path) -> None:
    plan_dict, _, _, _ = _make_sample_qgc_plan_dict()
    in_plan = tmp_path / "field.plan"
    in_plan.write_text(json.dumps(plan_dict), encoding="utf-8")

    # 1. Direct RoutedMission -> DJI .kmz with multi-battery split
    routed = route_mission(in_plan, spacing=12.0, speed=5.0, altitude=45.0, trigger_distance=10.0)
    assert routed.ok is True
    split = routed.split_by_battery(max_flight_time_sec=180.0, reserve_percent=20.0)
    assert split.ok is True and split.battery_count >= 2

    kmz_path = tmp_path / "mission_dji.kmz"
    routed.save(kmz_path, drone_profile="matrice30", battery_missions=split.missions)
    assert kmz_path.is_file()

    with zipfile.ZipFile(kmz_path, "r") as zf:
        names = set(zf.namelist())
        assert names == {"wpmz/template.kml", "wpmz/waylines.wpml"}
        tpl_xml = zf.read("wpmz/template.kml").decode("utf-8")
        wl_xml = zf.read("wpmz/waylines.wpml").decode("utf-8")

    ET.fromstring(tpl_xml)
    ET.fromstring(wl_xml)
    assert "<wpml:droneEnumValue>67</wpml:droneEnumValue>" in tpl_xml
    assert "<wpml:payloadEnumValue>52</wpml:payloadEnumValue>" in tpl_xml
    assert "<wpml:waylineId>0</wpml:waylineId>" in wl_xml
    assert "<wpml:waylineId>1</wpml:waylineId>" in wl_xml
    assert "<wpml:actionTriggerType>multipleDistance</wpml:actionTriggerType>" in wl_xml
    assert "<wpml:actionActuatorFunc>gimbalRotate</wpml:actionActuatorFunc>" in wl_xml

    # 2. CLI route with --camera, --max-flight-time, --dji-drone -> .kmz
    cli_kmz = tmp_path / "cli_m3e.kmz"
    rc = cli_main(
        [
            "route",
            str(in_plan),
            "-o",
            str(cli_kmz),
            "--altitude",
            "50",
            "--camera",
            "mavic3e",
            "--front-overlap",
            "80",
            "--side-overlap",
            "70",
            "--max-flight-time",
            "3",
            "--dji-drone",
            "mavic3e",
        ]
    )
    assert rc == 0
    assert cli_kmz.is_file()
    with zipfile.ZipFile(cli_kmz, "r") as zf:
        assert "wpmz/waylines.wpml" in zf.namelist()
        assert "<wpml:droneEnumValue>77</wpml:droneEnumValue>" in zf.read("wpmz/waylines.wpml").decode("utf-8")
