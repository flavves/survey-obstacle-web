"""Unit tests for ROS 2 ENU & MAVROS conversion helpers (runs without rclpy)."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROS2_PKG_DIR = Path(__file__).resolve().parents[1]
if str(ROS2_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(ROS2_PKG_DIR))

from survey_obstacle_planner_ros.converters import plan_mission_request  # noqa: E402

from survey_obstacle_planner import GeoPoint, LocalProjection  # noqa: E402


def test_ros2_plan_mission_request_produces_enu_poses_and_mavros_waypoints() -> None:
    origin = GeoPoint(lat=37.9512, lon=32.5648)
    proj = LocalProjection(origin)
    poly = [proj.to_geo(p) for p in [(0, 0), (240, 22), (255, -150), (25, -175), (-18, -80)]]
    barn = [proj.to_geo(p) for p in [(62, -45), (118, -40), (114, -84), (58, -88)]]
    tree = proj.to_geo((178.0, -96.0))
    home = proj.to_geo((-45.0, -25.0))

    payload = {
        "name": "ros2-konya-test",
        "frame_id": "map",
        "survey_polygon": [{"lat": p.lat, "lon": p.lon} for p in poly],
        "obstacles": [
            {"type": "polygon", "name": "Barn", "vertices": [{"lat": p.lat, "lon": p.lon} for p in barn]},
            {"type": "circle", "name": "Tree", "center": {"lat": tree.lat, "lon": tree.lon}, "radius": 22.0},
        ],
        "options": {
            "grid_angle": 5.0,
            "spacing": 18.0,
            "turnaround_distance": 5.0,
            "clearance": 2.0,
            "altitude": 40.0,
            "speed": 6.0,
            "home_position": {"lat": home.lat, "lon": home.lon},
            "route_approach": True,
            "route_return": True,
            "auto_optimize": True,
        },
        "export_format": "wpl",
    }

    resp = plan_mission_request(json.dumps(payload))
    assert resp["ok"] is True
    assert resp["frame_id"] == "map"
    assert resp["auto_optimized"] is True
    assert resp["optimal_angle"] == 87.0
    assert resp["stats"]["waypoint_count"] == len(resp["enu_poses"])
    assert len(resp["enu_poses"]) > 15

    # Verify normalized REP-103 ENU quaternions & altitude
    for pose in resp["enu_poses"]:
        norm = math.hypot(pose["qx"], pose["qy"], pose["qz"], pose["qw"])
        assert abs(norm - 1.0) < 1e-6
        assert pose["z"] == 40.0

    # Verify MAVROS waypoint list includes NAV_WAYPOINT, DO_SET_CAM_TRIGG_DIST, and RTL
    cmds = [item["command"] for item in resp["mavros_waypoints"]]
    assert 16 in cmds
    assert 206 in cmds
    assert cmds[-1] == 20
    assert resp["mavros_waypoints"][0]["is_current"] is True

    # Verify optional WPL export
    assert resp["exported_format"] == "wpl"
    assert resp["exported_content"].startswith("QGC WPL 110\n")


def test_ros2_request_accepts_free_endpoints_in_both_spellings() -> None:
    proj = LocalProjection(GeoPoint(lat=47.397742, lon=8.545594))

    def ring(points: list[tuple[float, float]]) -> list[dict[str, float]]:
        return [{"lat": p.lat, "lon": p.lon} for p in (proj.to_geo(xy) for xy in points)]

    def distance(**extra: bool) -> float:
        payload = {
            "survey_polygon": ring([(0, 0), (100, 0), (100, 60), (0, 60)]),
            "obstacles": [{"type": "polygon", "vertices": ring([(30, 10), (50, 10), (50, 45), (30, 45)])}],
            "options": {"grid_angle": 90.0, "spacing": 10.0, **extra},
        }
        resp = plan_mission_request(json.dumps(payload))
        assert resp["ok"] is True
        return resp["stats"]["total_distance"]

    fixed = distance()
    assert distance(free_endpoints=True) < fixed - 1
    assert distance(freeEndpoints=True) == distance(free_endpoints=True)


def test_ros2_request_handles_invalid_polygon_gracefully() -> None:
    resp = plan_mission_request({"survey_polygon": [[37.9, 32.5], [37.91, 32.51]]})
    assert resp["ok"] is False
    assert resp["error_code"] == "minVertices"
    assert resp["enu_poses"] == []
    assert resp["mavros_waypoints"] == []
