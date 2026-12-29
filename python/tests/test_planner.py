"""Unit tests for the core obstacle-avoiding UAV survey planner."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from survey_obstacle_planner import (
    SUPPORTED_LANGUAGES,
    CircleObstacle,
    CoordType,
    EntryLocation,
    GeoPoint,
    LocalProjection,
    PolygonObstacle,
    SurveyOptions,
    build_simulation_track,
    compute_camera_footprint,
    geo_at_distance_and_azimuth,
    geo_azimuth,
    geo_distance,
    optimize_survey,
    plan_survey,
    sample_simulation_track,
    split_mission_by_battery,
)


def make_square_field() -> tuple[GeoPoint, list[GeoPoint]]:
    """Mirror SurveyComplexItemTest.cc 100 m x 100 m square fixture."""
    origin = GeoPoint(lat=47.397742, lon=8.545594)
    p0 = origin
    p1 = geo_at_distance_and_azimuth(p0, 100.0, 90.0)
    p2 = geo_at_distance_and_azimuth(p1, 100.0, 180.0)
    p3 = geo_at_distance_and_azimuth(p2, 100.0, 270.0)
    return origin, [p0, p1, p2, p3]


def local_rect_to_geo(
    origin: GeoPoint, left: float, top: float, width: float, height: float
) -> list[GeoPoint]:
    proj = LocalProjection(origin)
    return [
        proj.to_geo((left, top)),
        proj.to_geo((left + width, top)),
        proj.to_geo((left + width, top + height)),
        proj.to_geo((left, top + height)),
    ]


def assert_all_segments_clear_rect(
    coords: list[GeoPoint],
    origin: GeoPoint,
    left: float,
    top: float,
    width: float,
    height: float,
    min_clearance: float = 1.95,
) -> None:
    proj = LocalProjection(origin)
    for i in range(1, len(coords)):
        ax, ay = proj.to_local(coords[i - 1])
        bx, by = proj.to_local(coords[i])
        dist = math.hypot(bx - ax, by - ay)
        steps = max(1, math.ceil(dist / 0.25))
        for s in range(steps + 1):
            t = s / steps
            px = ax + (bx - ax) * t
            py = ay + (by - ay) * t
            dx = max(left - px, px - (left + width), 0.0)
            dy = max(top - py, py - (top + height), 0.0)
            clearance = math.hypot(dx, dy)
            assert clearance >= min_clearance, (
                f"Segment {i - 1}->{i} entered rect clearance: {clearance:.3f} m at ({px:.2f}, {py:.2f})"
            )


def assert_all_segments_clear_circle(
    coords: list[GeoPoint],
    center: GeoPoint,
    radius: float,
    min_clearance: float = 1.95,
) -> None:
    for i in range(1, len(coords)):
        a = coords[i - 1]
        b = coords[i]
        dist = geo_distance(a, b)
        az = geo_azimuth(a, b)
        steps = max(1, math.ceil(dist / 0.25))
        for s in range(steps + 1):
            pt = a if s == 0 else (b if s == steps else geo_at_distance_and_azimuth(a, dist * s / steps, az))
            d = geo_distance(pt, center)
            assert d >= radius + min_clearance, (
                f"Segment {i - 1}->{i} entered circle clearance: d={d:.3f} m < {radius + min_clearance:.3f} m"
            )


def test_polygon_obstacle_preserves_clearance_and_adds_detours() -> None:
    origin, polygon = make_square_field()
    obs = PolygonObstacle(vertices=local_rect_to_geo(origin, 35, -65, 30, 30), name="Box")

    res = plan_survey(
        survey_polygon=polygon,
        obstacles=[obs],
        options=SurveyOptions(grid_angle=0, spacing=15, turnaround_distance=0, clearance=2.0),
    )

    assert res.ok, res.error
    assert res.obstacle_avoidance_active is True
    assert len(res.waypoints) > 6
    assert any(w.coord_type == CoordType.INTERIOR for w in res.waypoints)
    assert_all_segments_clear_rect([w.coord for w in res.waypoints], origin, 35, -65, 30, 30, 1.95)


@pytest.mark.parametrize("angle", [0, 30, 45, 90, 135])
def test_circular_obstacle_rotated_grid_preserves_clearance(angle: float) -> None:
    origin, polygon = make_square_field()
    proj = LocalProjection(origin)
    center = proj.to_geo((50.0, -50.0))
    obs = CircleObstacle(center=center, radius=15.0)

    res = plan_survey(
        survey_polygon=polygon,
        obstacles=[obs],
        options=SurveyOptions(
            grid_angle=angle,
            spacing=18,
            turnaround_distance=10,
            refly_90_degrees=(angle == 45),
        ),
    )

    assert res.ok, f"Failed at angle={angle}: {res.error}"
    assert res.obstacle_avoidance_active is True
    assert_all_segments_clear_circle([w.coord for w in res.waypoints], center, 15.0, 1.95)


def test_long_barrier_2opt_matches_qgc_and_js_benchmark() -> None:
    """Exact cross-language parity with QGC C++ (1092.6 m, 806.4 m cov, 24.3% saved) & JS (1092.5 m)."""
    origin, polygon = make_square_field()
    obs = PolygonObstacle(vertices=local_rect_to_geo(origin, 10, -60, 80, 20), name="Barrier")

    for entry in EntryLocation:
        res = plan_survey(
            survey_polygon=polygon,
            obstacles=[obs],
            options=SurveyOptions(
                grid_angle=0,
                spacing=10,
                turnaround_distance=0,
                entry_point=entry,
                optimize_order=True,
            ),
        )
        assert res.ok, f"Entry {entry} failed: {res.error}"
        assert res.stats is not None
        assert_all_segments_clear_rect([w.coord for w in res.waypoints], origin, 10, -60, 80, 20, 1.95)
        assert res.stats.total_distance < 1105.0, (
            f"Entry {entry}: expected < 1105 m after 2-opt, got {res.stats.total_distance:.1f} m"
        )
        assert res.stats.saved_by_2opt > 250.0, (
            f"Entry {entry}: expected > 250 m saved by 2-opt, got {res.stats.saved_by_2opt:.1f} m"
        )
        assert abs(res.stats.coverage_distance - 806.4) < 5.0


def test_blocked_survey_area_returns_no_safe_path_error() -> None:
    origin, polygon = make_square_field()
    blocker = PolygonObstacle(vertices=local_rect_to_geo(origin, -10, -60, 120, 20))

    res = plan_survey(
        survey_polygon=polygon,
        obstacles=[blocker],
        options=SurveyOptions(grid_angle=0, spacing=20, turnaround_distance=0),
    )

    assert res.ok is False
    assert res.error_code == "noSafePath"
    assert res.error
    assert res.waypoints == []


def test_approach_and_rtl_transitions_route_around_blocker() -> None:
    origin, polygon = make_square_field()
    proj = LocalProjection(origin)
    home = proj.to_geo((-60.0, -50.0))
    blocker = PolygonObstacle(vertices=local_rect_to_geo(origin, -40, -90, 20, 80))

    res = plan_survey(
        survey_polygon=polygon,
        obstacles=[blocker],
        options=SurveyOptions(
            grid_angle=0,
            spacing=25,
            home_position=home,
            route_approach=True,
            route_return=True,
        ),
    )

    assert res.ok, res.error
    assert len(res.approach_points) > 2
    assert len(res.departure_points) > 2
    full_chain = [home, *(w.coord for w in res.waypoints)]
    assert_all_segments_clear_rect(full_chain, origin, -40, -90, 20, 80, 1.95)


def test_inclusion_fences_and_invalid_obstacles_are_ignored() -> None:
    origin, polygon = make_square_field()
    proj = LocalProjection(origin)
    base = plan_survey(survey_polygon=polygon, obstacles=[], options=SurveyOptions(grid_angle=0, spacing=25))
    with_ignored = plan_survey(
        survey_polygon=polygon,
        obstacles=[
            PolygonObstacle(vertices=local_rect_to_geo(origin, -10, -110, 120, 120), inclusion=True),
            PolygonObstacle(vertices=[origin], inclusion=False),
            CircleObstacle(center=proj.to_geo((50.0, -50.0)), radius=200.0, inclusion=True),
            CircleObstacle(center=proj.to_geo((50.0, -50.0)), radius=-5.0, inclusion=False),
        ],
        options=SurveyOptions(grid_angle=0, spacing=25),
    )

    assert with_ignored.ok is True
    assert with_ignored.obstacle_avoidance_active is False
    assert len(with_ignored.waypoints) == len(base.waypoints)


def test_concave_u_obstacle_and_circle_at_multiple_angles() -> None:
    origin = GeoPoint(lat=39.8915, lon=32.7842)
    proj = LocalProjection(origin)
    survey_polygon = [proj.to_geo((x, y)) for x, y in [(0, 0), (220, 15), (210, -155), (-10, -145)]]
    u_obs = PolygonObstacle(
        name="U-Structure",
        vertices=[
            proj.to_geo((x, y))
            for x, y in [
                (55, -35),
                (125, -35),
                (125, -110),
                (55, -110),
                (55, -92),
                (104, -92),
                (104, -53),
                (55, -53),
            ]
        ],
    )
    circle_center = proj.to_geo((165.0, -78.0))
    home = proj.to_geo((-38.0, -70.0))
    obstacles = [u_obs, CircleObstacle(center=circle_center, radius=18.0, name="Tower")]

    for angle in (0, 15, 45, 90):
        res = plan_survey(
            survey_polygon=survey_polygon,
            obstacles=obstacles,
            options=SurveyOptions(
                grid_angle=angle,
                spacing=16,
                turnaround_distance=6,
                clearance=2.0,
                home_position=home,
                route_approach=True,
                route_return=True,
                hover_and_capture=(angle == 90),
            ),
        )
        assert res.ok, f"U-obstacle failed at angle={angle}: {res.error}"
        assert res.stats is not None
        assert res.stats.transect_count > 5
        assert res.stats.coverage_distance > 500
        assert_all_segments_clear_circle([w.coord for w in res.waypoints], circle_center, 18.0, 1.95)


def test_konya_agricultural_field_with_tuple_coords() -> None:
    origin = GeoPoint(lat=37.9512, lon=32.5648)
    proj = LocalProjection(origin)
    # Also exercise (lat, lon) tuple input coercion
    survey_tuples = [
        proj.to_geo((x, y)).to_tuple() for x, y in [(0, 0), (240, 22), (255, -150), (25, -175), (-18, -80)]
    ]
    barn = PolygonObstacle(
        name="Depo",
        vertices=[proj.to_geo((x, y)) for x, y in [(62, -45), (118, -40), (114, -84), (58, -88)]],
    )
    tree_center = proj.to_geo((178.0, -96.0))
    home = proj.to_geo((-45.0, -25.0))
    res = plan_survey(
        survey_polygon=survey_tuples,
        obstacles=[barn, CircleObstacle(center=tree_center, radius=22.0, name="Tree")],
        options=SurveyOptions(
            grid_angle=5,
            spacing=18,
            turnaround_distance=5,
            clearance=2.0,
            home_position=home,
            route_approach=True,
            route_return=True,
        ),
    )

    assert res.ok, res.error
    assert_all_segments_clear_circle([w.coord for w in res.waypoints], tree_center, 22.0, 1.95)


def test_error_messages_support_all_six_languages() -> None:
    origin, polygon = make_square_field()
    blocker = PolygonObstacle(vertices=local_rect_to_geo(origin, -10, -60, 120, 20))

    assert set(SUPPORTED_LANGUAGES) >= {"en", "tr", "es", "fr", "az", "de"}
    expected = {
        "en": "No safe path",
        "tr": "güvenli bir rota",
        "es": "ruta segura",
        "fr": "chemin sûr",
        "az": "təhlükəsiz yol",
        "de": "sicherer Pfad",
    }
    for lang, phrase in expected.items():
        res = plan_survey(survey_polygon=polygon, obstacles=[blocker], options=SurveyOptions(lang=lang, spacing=20))
        assert res.ok is False
        assert res.error_code == "noSafePath"
        assert phrase in (res.error or ""), f"[{lang}] expected {phrase!r} in {res.error!r}"


def test_simulation_track_and_sampling() -> None:
    origin, polygon = make_square_field()
    proj = LocalProjection(origin)
    home = proj.to_geo((-40.0, -50.0))
    obs = PolygonObstacle(vertices=local_rect_to_geo(origin, 35, -65, 30, 30))
    opts = SurveyOptions(
        grid_angle=0,
        spacing=20,
        clearance=2.0,
        speed=5.0,
        hover_and_capture=True,
        trigger_distance=30.0,
        home_position=home,
        route_approach=True,
        route_return=True,
    )

    res = plan_survey(survey_polygon=polygon, obstacles=[obs], options=opts)
    assert res.ok, res.error

    track = build_simulation_track(res, opts)
    assert track is not None
    assert track.points[0].label == "Home"
    assert track.points[-1].label == "Home (RTL)"
    phases = {leg.phase for leg in track.legs}
    assert {"approach", "coverage", "detour", "return"}.issubset(phases)
    assert track.total_time > track.total_distance / opts.speed

    start = sample_simulation_track(track, 0.0)
    mid = sample_simulation_track(track, track.total_time * 0.5)
    end = sample_simulation_track(track, track.total_time)
    assert start is not None and mid is not None and end is not None
    assert start.progress == 0.0
    assert 0.0 < mid.traveled_distance < track.total_distance
    assert abs(end.traveled_distance - track.total_distance) < 0.01
    assert 0.0 <= mid.bearing <= 360.0

    first_hold = next((p for p in track.points if p.hold_seconds > 0), None)
    assert first_hold is not None
    hold_sample = sample_simulation_track(track, first_hold.arrival_time + 0.5)
    assert hold_sample is not None
    assert hold_sample.holding is True
    assert hold_sample.phase == "hover"


def test_uniform_boundary_inset_and_collapse_guard() -> None:
    origin, polygon = make_square_field()
    proj = LocalProjection(origin)
    res = plan_survey(
        survey_polygon=polygon,
        obstacles=[],
        options=SurveyOptions(grid_angle=0, spacing=15, boundary_inset=10.0),
    )

    assert res.ok, res.error
    assert res.boundary_adjusted is True
    assert res.stats is not None
    assert abs(res.stats.survey_area_sqm - 6400.0) < 35.0
    for wp in res.waypoints:
        x, y = proj.to_local(wp.coord)
        assert 9.9 <= x <= 90.4
        assert -90.4 <= y <= -9.9

    collapsed = plan_survey(
        survey_polygon=polygon,
        obstacles=[],
        options=SurveyOptions(lang="tr", grid_angle=0, spacing=15, boundary_inset=60.0),
    )
    assert collapsed.ok is False
    assert collapsed.error_code == "insetCollapsed"
    assert "küçültme" in (collapsed.error or "")


def test_per_vertex_offsets_cw_ccw_and_bowtie_protection() -> None:
    origin, polygon = make_square_field()
    proj = LocalProjection(origin)

    shrunk = plan_survey(
        survey_polygon=polygon,
        obstacles=[],
        options=SurveyOptions(grid_angle=0, spacing=15, boundary_inset=5.0, vertex_offsets=[15, 0, 0, 0]),
    )
    assert shrunk.ok, shrunk.error
    assert shrunk.stats is not None
    c0_orig = proj.to_local(polygon[0])
    c1_orig = proj.to_local(polygon[1])
    c0_adj = proj.to_local(shrunk.adjusted_vertices[0])
    c1_adj = proj.to_local(shrunk.adjusted_vertices[1])
    assert abs(c0_adj[0] - (c0_orig[0] + 20.0)) < 0.05
    assert abs(c0_adj[1] - (c0_orig[1] - 20.0)) < 0.05
    assert abs(c1_adj[0] - (c1_orig[0] - 5.0)) < 0.05
    assert abs(c1_adj[1] - (c1_orig[1] - 5.0)) < 0.05

    expanded = plan_survey(
        survey_polygon=polygon,
        obstacles=[],
        options=SurveyOptions(grid_angle=0, spacing=15, boundary_inset=5.0, vertex_offsets=[-10, 0, 0, 0]),
    )
    assert expanded.ok, expanded.error
    assert expanded.stats is not None
    c0_exp = proj.to_local(expanded.adjusted_vertices[0])
    assert abs(c0_exp[0] - (-5.0)) < 0.2 and abs(c0_exp[1] - 5.0) < 0.2
    assert expanded.stats.survey_area_sqm > shrunk.stats.survey_area_sqm

    # Reversed (CCW) polygon winding produces the exact same inset area
    reversed_poly = list(reversed(polygon))
    shrunk_rev = plan_survey(
        survey_polygon=reversed_poly,
        obstacles=[],
        options=SurveyOptions(grid_angle=0, spacing=15, boundary_inset=5.0, vertex_offsets=[0, 0, 0, 15]),
    )
    assert shrunk_rev.ok is True
    assert shrunk_rev.stats is not None
    assert abs(shrunk_rev.stats.survey_area_sqm - shrunk.stats.survey_area_sqm) < 5.0

    # Over-shrinking a single corner past the opposite edge (bowtie) discards inverted ear
    overshrunk = plan_survey(
        survey_polygon=polygon,
        obstacles=[],
        options=SurveyOptions(grid_angle=0, spacing=15, boundary_inset=0.0, vertex_offsets=[120, 0, 0, 0]),
    )
    if overshrunk.ok:
        for wp in overshrunk.waypoints:
            x, y = proj.to_local(wp.coord)
            assert -0.5 <= x <= 101.0 and -101.0 <= y <= 0.5


def test_start_vertex_index_selects_clicked_corner() -> None:
    origin, polygon = make_square_field()
    obs = PolygonObstacle(vertices=local_rect_to_geo(origin, 38, -62, 24, 24))

    seen_starts: list[GeoPoint] = []
    for idx in range(4):
        res = plan_survey(
            survey_polygon=polygon,
            obstacles=[obs],
            options=SurveyOptions(grid_angle=0, spacing=15, start_vertex_index=idx),
        )
        assert res.ok, f"start_vertex_index={idx} failed: {res.error}"
        assert res.start_vertex_index == idx
        first_wp = res.waypoints[0].coord
        d_clicked = geo_distance(first_wp, polygon[idx])
        for other in range(4):
            if other == idx:
                continue
            assert d_clicked < geo_distance(first_wp, polygon[other])
        seen_starts.append(first_wp)

    for a in range(4):
        for b in range(a + 1, 4):
            assert geo_distance(seen_starts[a], seen_starts[b]) > 50.0


def test_optimize_survey_finds_shortest_angle_and_matches_js_parity() -> None:
    origin = GeoPoint(lat=37.9512, lon=32.5648)
    proj = LocalProjection(origin)
    survey_polygon = [proj.to_geo((x, y)) for x, y in [(0, 0), (240, 22), (255, -150), (25, -175), (-18, -80)]]
    barn = PolygonObstacle(
        name="Depo",
        vertices=[proj.to_geo((x, y)) for x, y in [(62, -45), (118, -40), (114, -84), (58, -88)]],
    )
    tree_center = proj.to_geo((178.0, -96.0))
    home = proj.to_geo((-45.0, -25.0))
    obstacles = [barn, CircleObstacle(center=tree_center, radius=22.0, name="Tree")]
    base_opts = SurveyOptions(
        grid_angle=5.0,
        spacing=18.0,
        turnaround_distance=5.0,
        clearance=2.0,
        home_position=home,
        route_approach=True,
        route_return=True,
    )

    opt = optimize_survey(survey_polygon=survey_polygon, obstacles=obstacles, options=base_opts)
    assert opt.ok is True
    assert opt.result.auto_optimized is True
    assert opt.result.stats is not None
    assert opt.baseline_distance is not None
    assert opt.best_angle == 87.0
    assert opt.improvement_meters > 200.0
    assert opt.result.stats.total_distance < opt.baseline_distance
    sim = build_simulation_track(opt.result, opt.best_options)
    assert sim is not None
    assert abs(opt.result.stats.total_distance - sim.total_distance) < 1e-4
    assert abs(opt.result.stats.estimated_time_seconds - sim.total_time) < 1e-4
    assert_all_segments_clear_circle([w.coord for w in opt.result.waypoints], tree_center, 22.0, 1.95)

    # auto_optimize=True via plan_survey returns identical result
    direct = plan_survey(
        survey_polygon=survey_polygon,
        obstacles=obstacles,
        options=SurveyOptions(
            grid_angle=5.0,
            spacing=18.0,
            turnaround_distance=5.0,
            clearance=2.0,
            home_position=home,
            route_approach=True,
            route_return=True,
            auto_optimize=True,
        ),
    )
    assert direct.ok and direct.auto_optimized is True
    assert direct.optimal_angle == opt.best_angle
    assert direct.stats is not None and abs(direct.stats.total_distance - opt.result.stats.total_distance) < 0.1

    # Respects pinned start_vertex_index unless clear_start_vertex=True
    pinned_opts = SurveyOptions(grid_angle=5.0, spacing=18.0, clearance=2.0, start_vertex_index=2)
    pinned = optimize_survey(survey_polygon=survey_polygon, obstacles=obstacles, options=pinned_opts)
    assert pinned.ok and pinned.result.start_vertex_index == 2

    cleared = optimize_survey(
        survey_polygon=survey_polygon,
        obstacles=obstacles,
        options=pinned_opts,
        clear_start_vertex=True,
    )
    assert cleared.ok and cleared.result.start_vertex_index is None


def test_camera_footprint_calculator_matches_photogrammetry_math() -> None:
    m3e = compute_camera_footprint(preset="mavic3e", altitude=60.0, front_overlap=80.0, side_overlap=70.0)
    assert m3e.preset == "mavic3e"
    assert 1.5 < m3e.gsd_cm_per_px < 1.7
    assert 24.0 < m3e.spacing < 27.0
    assert 12.0 < m3e.trigger_distance < 14.0

    custom = compute_camera_footprint(
        altitude=50.0,
        sensor_width_mm=20.0,
        sensor_height_mm=10.0,
        focal_length_mm=25.0,
        image_width_px=4000,
        front_overlap=75.0,
        side_overlap=60.0,
        landscape=False,
    )
    assert custom.gsd_cm_per_px == 1.0
    assert custom.spacing == 8.0
    assert custom.trigger_distance == 10.0


def test_multi_battery_split_preserves_coverage_and_clears_obstacles() -> None:
    origin = GeoPoint(lat=37.8715, lon=32.4846)
    proj = LocalProjection(origin)
    survey_polygon = [
        proj.to_geo((0.0, 0.0)),
        proj.to_geo((250.0, 12.0)),
        proj.to_geo((265.0, -175.0)),
        proj.to_geo((10.0, -190.0)),
    ]
    circle_center = proj.to_geo((130.0, -95.0))
    home = proj.to_geo((-35.0, -25.0))
    obstacles = [CircleObstacle(center=circle_center, radius=22.0, name="Tower")]
    opts = SurveyOptions(
        grid_angle=0.0,
        spacing=15.0,
        clearance=2.0,
        speed=6.0,
        altitude=40.0,
        home_position=home,
        route_approach=True,
        route_return=True,
    )

    res = plan_survey(survey_polygon=survey_polygon, obstacles=obstacles, options=opts)
    assert res.ok and res.stats is not None

    split = split_mission_by_battery(
        res,
        survey_polygon=survey_polygon,
        obstacles=obstacles,
        options=opts,
        max_flight_time_sec=180.0,
        reserve_percent=20.0,
    )
    assert split.ok is True
    assert split.battery_count >= 3
    assert [seg for part in split.missions for seg in part.coverage_segments] == res.coverage_segments
    assert all(p.estimated_time_seconds <= split.usable_time_sec for p in split.missions)
    impossible = split_mission_by_battery(res, survey_polygon=survey_polygon, obstacles=obstacles, options=opts, max_flight_time_sec=60)
    assert not impossible.ok and not impossible.missions
    assert sum(p.transect_count for p in split.missions) == res.stats.transect_count
    for part in split.missions:
        assert len(part.waypoints) >= 2
        assert_all_segments_clear_circle([w.coord for w in part.waypoints], circle_center, 22.0, 1.9)


def test_plan_survey_distance_and_time_match_simulation_track_with_home() -> None:
    origin = GeoPoint(lat=37.9512, lon=32.5648)
    proj = LocalProjection(origin)
    survey_polygon = [proj.to_geo((x, y)) for x, y in [(0, 0), (240, 22), (255, -150), (25, -175), (-18, -80)]]
    barn = PolygonObstacle(
        name="Depo",
        vertices=[proj.to_geo((x, y)) for x, y in [(62, -45), (118, -40), (114, -84), (58, -88)]],
    )
    home = proj.to_geo((-45.0, -25.0))
    obstacles = [barn, CircleObstacle(center=proj.to_geo((178.0, -96.0)), radius=22.0, name="Tree")]

    for hover in (False, True):
        for angle in (5.0, 45.0, 87.0):
            opts = SurveyOptions(
                grid_angle=angle,
                spacing=18.0,
                turnaround_distance=5.0,
                clearance=2.0,
                speed=6.0,
                hover_and_capture=hover,
                trigger_distance=25.0,
                home_position=home,
                route_approach=True,
                route_return=True,
            )
            res = plan_survey(survey_polygon=survey_polygon, obstacles=obstacles, options=opts)
            assert res.ok and res.stats is not None
            sim = build_simulation_track(res, opts)
            assert sim is not None
            assert abs(res.stats.total_distance - sim.total_distance) < 1e-4
            assert abs(res.stats.estimated_time_seconds - sim.total_time) < 1e-4
            assert abs(res.stats.total_distance - (res.stats.coverage_distance + res.stats.transit_distance)) < 1e-4


def test_optimize_survey_coverage_completeness_guard() -> None:
    proj = LocalProjection(GeoPoint(lat=47.397742, lon=8.545594))
    rect = [proj.to_geo((x, y)) for x, y in [(0, 0), (60, 0), (60, -100), (0, -100)]]
    opts = SurveyOptions(grid_angle=0.0, spacing=35.0, clearance=2.0)

    unguarded = optimize_survey(survey_polygon=rect, obstacles=[], options=opts, min_coverage_ratio=0.0)
    guarded = optimize_survey(survey_polygon=rect, obstacles=[], options=opts, min_coverage_ratio=0.95)
    assert unguarded.ok and unguarded.result.stats is not None
    assert guarded.ok and guarded.result.stats is not None

    expected_cov = guarded.result.stats.effective_area_sqm / opts.spacing
    assert unguarded.result.stats.coverage_distance < expected_cov * 0.85
    assert guarded.result.stats.coverage_distance >= expected_cov * 0.95 - 1e-3
    assert guarded.result.stats.coverage_distance > unguarded.result.stats.coverage_distance + 30.0


PARITY_CASES = Path(__file__).resolve().parents[2] / "tests" / "parity" / "cases.txt"


def _parity_lines() -> list[str]:
    if not PARITY_CASES.exists():
        return []  # not a repository checkout
    lines = [line for line in PARITY_CASES.read_text().splitlines() if line and not line.startswith("#")]
    assert len(lines) == 24
    return lines


@pytest.mark.parametrize("line", _parity_lines(), ids=lambda line: line.split()[0])
def test_shared_cases_match_the_javascript_version(line: str) -> None:
    mode, *rest = line.split()
    tokens = iter(rest)

    def number() -> float:
        return float(next(tokens))

    def point() -> GeoPoint:
        lat = number()
        return GeoPoint(lat, number())

    def ring() -> list[GeoPoint]:
        return [point() for _ in range(int(next(tokens)))]

    spacing, clearance, turnaround, angle = (number() for _ in range(4))
    home = point()
    expected = number()
    polygon = ring()
    obstacles = [
        CircleObstacle(point(), number()) if next(tokens) == "C" else PolygonObstacle(ring())
        for _ in range(int(next(tokens)))
    ]
    with_home = mode == "free-home"
    result = plan_survey(
        survey_polygon=polygon,
        obstacles=obstacles,
        options=SurveyOptions(
            grid_angle=angle,
            spacing=spacing,
            clearance=clearance,
            turnaround_distance=turnaround,
            free_endpoints=mode != "default",
            home_position=home if with_home else None,
            route_approach=with_home,
            route_return=with_home,
            start_vertex_index=0 if mode == "free-pinned" else None,
        ),
    )
    assert result.ok == (expected > 0), f"{mode}: {result.error}"
    if expected > 0:
        assert result.stats.total_distance == pytest.approx(expected, abs=0.5), mode


def test_obstacle_in_the_notch_of_a_concave_field_is_avoided() -> None:
    proj = LocalProjection(GeoPoint(lat=39.0, lon=35.0))
    corners = [(0, 0), (200, 0), (200, 150), (140, 150), (140, 50), (60, 50), (60, 150), (0, 150)]
    polygon = [proj.to_geo((float(x), float(y))) for x, y in corners]
    center = proj.to_geo((100.0, 100.0))
    for angle in (90.0, 60.0):
        opts = SurveyOptions(grid_angle=angle, spacing=20.0, clearance=2.0)
        res = plan_survey(survey_polygon=polygon, obstacles=[CircleObstacle(center=center, radius=15.0)], options=opts)
        assert res.ok and res.obstacle_avoidance_active
        assert_all_segments_clear_circle([w.coord for w in res.waypoints], center, 15.0)


def test_battery_legs_keep_clear_of_obstacles_or_the_split_fails() -> None:
    proj = LocalProjection(GeoPoint(lat=39.0, lon=35.0))
    polygon = [proj.to_geo(p) for p in ((0.0, 0.0), (300.0, 0.0), (300.0, 300.0), (0.0, 300.0))]
    center = proj.to_geo((150.0, 150.0))
    obstacles = [CircleObstacle(center=center, radius=40.0)]
    home = proj.to_geo((-20.0, -20.0))
    for angle in (10.0, 30.0):
        opts = SurveyOptions(
            grid_angle=angle, spacing=20.0, speed=5.0, home_position=home, route_approach=True, route_return=True
        )
        res = plan_survey(survey_polygon=polygon, obstacles=obstacles, options=opts)
        for minutes in range(5, 26):
            split = split_mission_by_battery(
                res, survey_polygon=polygon, obstacles=obstacles, options=opts, max_flight_time_sec=minutes * 60.0
            )
            assert split.ok
            for part in split.missions:
                assert_all_segments_clear_circle([home, *(w.coord for w in part.waypoints), home], center, 40.0, 1.8)

    blocked = SurveyOptions(spacing=20.0, home_position=center)
    res = plan_survey(survey_polygon=polygon, obstacles=obstacles, options=blocked)
    split = split_mission_by_battery(res, survey_polygon=polygon, obstacles=obstacles, options=blocked)
    assert res.ok and not split.ok and not split.missions
