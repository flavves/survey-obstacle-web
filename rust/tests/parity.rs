use survey_obstacle_planner::{
    build_simulation_track, compute_camera_footprint, export_geojson, export_kml, export_qgc_plan,
    export_waypoints, geo_at_distance_and_azimuth, geo_azimuth, geo_distance, optimize_survey,
    plan_mission, plan_survey, split_mission_by_battery, CameraFootprintOptions, EntryLocation,
    GeoPoint, LocalProjection, MissionInput, Obstacle, OptimizeOptions, Point2D, SurveyOptions,
};

fn make_square_field() -> (GeoPoint, Vec<GeoPoint>) {
    let origin = GeoPoint::new(47.397742, 8.545594);
    let p0 = origin;
    let p1 = geo_at_distance_and_azimuth(p0, 100.0, 90.0);
    let p2 = geo_at_distance_and_azimuth(p1, 100.0, 180.0);
    let p3 = geo_at_distance_and_azimuth(p2, 100.0, 270.0);
    (origin, vec![p0, p1, p2, p3])
}

fn local_rect_to_geo(
    origin: GeoPoint,
    left: f64,
    top: f64,
    width: f64,
    height: f64,
) -> Vec<GeoPoint> {
    let proj = LocalProjection::new(origin);
    vec![
        proj.to_geo(Point2D::new(left, top)),
        proj.to_geo(Point2D::new(left + width, top)),
        proj.to_geo(Point2D::new(left + width, top + height)),
        proj.to_geo(Point2D::new(left, top + height)),
    ]
}

fn assert_all_segments_clear_rect(
    coords: &[GeoPoint],
    origin: GeoPoint,
    left: f64,
    top: f64,
    width: f64,
    height: f64,
    min_clearance: f64,
) {
    let proj = LocalProjection::new(origin);
    for w in coords.windows(2) {
        let a = proj.to_local(w[0]);
        let b = proj.to_local(w[1]);
        let dist = (b.x - a.x).hypot(b.y - a.y);
        let steps = (dist / 0.25).ceil().max(1.0) as usize;
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let px = a.x + (b.x - a.x) * t;
            let py = a.y + (b.y - a.y) * t;
            let dx = (left - px).max(px - (left + width)).max(0.0);
            let dy = (top - py).max(py - (top + height)).max(0.0);
            let clearance = dx.hypot(dy);
            assert!(
                clearance >= min_clearance,
                "Segment entered rect clearance: {clearance:.3} m at ({px:.2}, {py:.2})"
            );
        }
    }
}

fn assert_all_segments_clear_circle(
    coords: &[GeoPoint],
    center: GeoPoint,
    radius: f64,
    min_clearance: f64,
) {
    for w in coords.windows(2) {
        let (a, b) = (w[0], w[1]);
        let dist = geo_distance(a, b);
        let az = geo_azimuth(a, b);
        let steps = (dist / 0.25).ceil().max(1.0) as usize;
        for s in 0..=steps {
            let pt = if s == 0 {
                a
            } else if s == steps {
                b
            } else {
                geo_at_distance_and_azimuth(a, dist * s as f64 / steps as f64, az)
            };
            let d = geo_distance(pt, center);
            assert!(
                d >= radius + min_clearance,
                "Segment entered circle clearance: d={d:.3} m < {:.3} m",
                radius + min_clearance
            );
        }
    }
}

#[test]
fn polygon_obstacle_clearance() {
    let (origin, poly) = make_square_field();
    let obs = Obstacle::polygon(local_rect_to_geo(origin, 35.0, -65.0, 30.0, 30.0), "Box");
    let opts = SurveyOptions {
        spacing: 15.0,
        clearance: 2.0,
        ..SurveyOptions::default()
    };
    let res = plan_survey(&poly, &[obs], &opts);
    assert!(res.ok, "{}", res.error);
    assert!(res.obstacle_avoidance_active);
    let coords: Vec<GeoPoint> = res.waypoints.iter().map(|w| w.coord).collect();
    assert_all_segments_clear_rect(&coords, origin, 35.0, -65.0, 30.0, 30.0, 1.95);
}

#[test]
fn circular_obstacle_rotated_grid() {
    let (origin, poly) = make_square_field();
    let proj = LocalProjection::new(origin);
    let center = proj.to_geo(Point2D::new(50.0, -50.0));
    let obs = Obstacle::circle(center, 15.0, "Tower");

    for angle in [0.0, 30.0, 45.0, 90.0, 135.0] {
        let opts = SurveyOptions {
            grid_angle: angle,
            spacing: 18.0,
            turnaround_distance: 10.0,
            refly_90_degrees: angle == 45.0,
            ..SurveyOptions::default()
        };
        let res = plan_survey(&poly, &[obs.clone()], &opts);
        assert!(res.ok, "angle={angle}: {}", res.error);
        let coords: Vec<GeoPoint> = res.waypoints.iter().map(|w| w.coord).collect();
        assert_all_segments_clear_circle(&coords, center, 15.0, 1.95);
    }
}

#[test]
fn long_barrier_2opt_parity() {
    let (origin, poly) = make_square_field();
    let obs = Obstacle::polygon(
        local_rect_to_geo(origin, 10.0, -60.0, 80.0, 20.0),
        "Barrier",
    );
    for entry in [
        EntryLocation::TopLeft,
        EntryLocation::TopRight,
        EntryLocation::BottomLeft,
        EntryLocation::BottomRight,
    ] {
        let opts = SurveyOptions {
            spacing: 10.0,
            entry_point: entry,
            optimize_order: true,
            ..SurveyOptions::default()
        };
        let res = plan_survey(&poly, &[obs.clone()], &opts);
        assert!(res.ok, "{}", res.error);
        let stats = res.stats.as_ref().unwrap();
        let coords: Vec<GeoPoint> = res.waypoints.iter().map(|w| w.coord).collect();
        assert_all_segments_clear_rect(&coords, origin, 10.0, -60.0, 80.0, 20.0, 1.95);
        assert!(stats.total_distance < 1105.0);
        assert!(stats.saved_by_2opt > 250.0);
        assert!((stats.coverage_distance - 806.4).abs() < 5.0);
    }
}

#[test]
fn blocked_area_returns_no_safe_path() {
    let (origin, poly) = make_square_field();
    let blocker = Obstacle::polygon(local_rect_to_geo(origin, -10.0, -60.0, 120.0, 20.0), "Wall");
    let res = plan_survey(&poly, &[blocker], &SurveyOptions::default());
    assert!(!res.ok);
    assert_eq!(res.error_code, "noSafePath");
}

#[test]
fn konya_optimize_and_simulation_parity() {
    let origin = GeoPoint::new(37.9512, 32.5648);
    let proj = LocalProjection::new(origin);
    let poly: Vec<GeoPoint> = [(0.0, 0.0), (240.0, 22.0), (255.0, -150.0), (25.0, -175.0), (-18.0, -80.0)]
        .iter()
        .map(|&(x, y)| proj.to_geo(Point2D::new(x, y)))
        .collect();
    let tree = proj.to_geo(Point2D::new(178.0, -96.0));
    let barn = Obstacle::polygon(
        [(62.0, -45.0), (118.0, -40.0), (114.0, -84.0), (58.0, -88.0)]
            .iter()
            .map(|&(x, y)| proj.to_geo(Point2D::new(x, y)))
            .collect(),
        "Barn",
    );
    let obstacles = vec![barn, Obstacle::circle(tree, 22.0, "Tree")];
    let opts = SurveyOptions {
        grid_angle: 5.0,
        spacing: 18.0,
        turnaround_distance: 5.0,
        clearance: 2.0,
        speed: 6.0,
        home_position: Some(proj.to_geo(Point2D::new(-45.0, -25.0))),
        route_approach: true,
        route_return: true,
        ..SurveyOptions::default()
    };

    let opt = optimize_survey(&poly, &obstacles, &opts, &OptimizeOptions::default());
    assert!(opt.ok);
    assert_eq!(opt.best_angle, 87.0);
    let stats = opt.result.stats.as_ref().unwrap();
    assert!((stats.total_distance - 3025.86).abs() < 2.0, "got {}", stats.total_distance);
    assert!(opt.improvement_meters > 200.0);

    let sim = build_simulation_track(&opt.result, &opt.best_options).unwrap();
    assert!((stats.total_distance - sim.total_distance).abs() < 1e-4);
    assert!((stats.estimated_time_seconds - sim.total_time).abs() < 1e-4);

    let coords: Vec<GeoPoint> = opt.result.waypoints.iter().map(|w| w.coord).collect();
    assert_all_segments_clear_circle(&coords, tree, 22.0, 1.95);
}

#[test]
fn coverage_completeness_guard() {
    let proj = LocalProjection::new(GeoPoint::new(47.397742, 8.545594));
    let rect: Vec<GeoPoint> = [(0.0, 0.0), (60.0, 0.0), (60.0, -100.0), (0.0, -100.0)]
        .iter()
        .map(|&(x, y)| proj.to_geo(Point2D::new(x, y)))
        .collect();
    let opts = SurveyOptions {
        spacing: 35.0,
        clearance: 2.0,
        ..SurveyOptions::default()
    };

    let unguarded = optimize_survey(
        &rect,
        &[],
        &opts,
        &OptimizeOptions {
            min_coverage_ratio: 0.0,
            ..OptimizeOptions::default()
        },
    );
    let guarded = optimize_survey(
        &rect,
        &[],
        &opts,
        &OptimizeOptions {
            min_coverage_ratio: 0.95,
            ..OptimizeOptions::default()
        },
    );
    let u_cov = unguarded.result.stats.as_ref().unwrap().coverage_distance;
    let g_stats = guarded.result.stats.as_ref().unwrap();
    let expected_cov = g_stats.effective_area_sqm / opts.spacing;
    assert!(u_cov < expected_cov * 0.85);
    assert!(g_stats.coverage_distance >= expected_cov * 0.95 - 1e-3);
}

#[test]
fn boundary_inset_per_vertex_start_corner_camera_battery_and_exporters() {
    let (_origin, poly) = make_square_field();
    let shrunk = plan_survey(
        &poly,
        &[],
        &SurveyOptions {
            spacing: 15.0,
            boundary_inset: 10.0,
            ..SurveyOptions::default()
        },
    );
    assert!(shrunk.ok);
    assert!((shrunk.stats.as_ref().unwrap().survey_area_sqm - 6400.0).abs() < 35.0);

    let collapsed = plan_survey(
        &poly,
        &[],
        &SurveyOptions {
            boundary_inset: 60.0,
            ..SurveyOptions::default()
        },
    );
    assert!(!collapsed.ok);
    assert_eq!(collapsed.error_code, "insetCollapsed");

    // Start corner pinning
    for idx in 0..4 {
        let sv = plan_survey(
            &poly,
            &[],
            &SurveyOptions {
                spacing: 15.0,
                start_vertex_index: Some(idx),
                ..SurveyOptions::default()
            },
        );
        assert!(sv.ok);
        let d_clicked = geo_distance(sv.waypoints[0].coord, poly[idx]);
        for other in 0..4 {
            if other != idx {
                assert!(d_clicked < geo_distance(sv.waypoints[0].coord, poly[other]));
            }
        }
    }

    // Camera footprint calculator
    let fp = compute_camera_footprint(&CameraFootprintOptions {
        preset: "mavic3e".to_string(),
        altitude: 60.0,
        front_overlap: 80.0,
        side_overlap: 70.0,
        ..CameraFootprintOptions::default()
    });
    assert!(fp.gsd_cm_per_px > 1.5 && fp.gsd_cm_per_px < 1.7);
    assert!(fp.spacing > 24.0 && fp.spacing < 27.0);

    // Multi-battery split + exporters
    let origin = GeoPoint::new(37.8715, 32.4846);
    let proj = LocalProjection::new(origin);
    let circle_center = proj.to_geo(Point2D::new(130.0, -95.0));
    let mission = MissionInput {
        name: "rust-export-test".to_string(),
        survey_polygon: [(0.0, 0.0), (250.0, 12.0), (265.0, -175.0), (10.0, -190.0)]
            .iter()
            .map(|&(x, y)| proj.to_geo(Point2D::new(x, y)))
            .collect(),
        obstacles: vec![Obstacle::circle(circle_center, 22.0, "Tower")],
        options: SurveyOptions {
            spacing: 15.0,
            speed: 6.0,
            altitude: 40.0,
            home_position: Some(proj.to_geo(Point2D::new(-35.0, -25.0))),
            route_approach: true,
            route_return: true,
            ..SurveyOptions::default()
        },
    };
    let res = plan_mission(&mission);
    assert!(res.ok);

    let split = split_mission_by_battery(
        &res,
        &mission.survey_polygon,
        &mission.obstacles,
        &mission.options,
        180.0,
        20.0,
    );
    assert!(split.ok && split.battery_count >= 3);
    let total_tr: usize = split.missions.iter().map(|m| m.transect_count).sum();
    assert_eq!(total_tr, res.stats.as_ref().unwrap().transect_count);
    for part in &split.missions {
        let coords: Vec<GeoPoint> = part.waypoints.iter().map(|w| w.coord).collect();
        assert_all_segments_clear_circle(&coords, circle_center, 22.0, 1.9);
    }

    assert!(export_kml(&res, &mission).contains("Flight Path"));
    assert!(export_geojson(&res, &mission).contains("\"FeatureCollection\""));
    assert!(export_qgc_plan(&res, &mission).contains("\"fileType\": \"Plan\""));
    assert!(export_waypoints(&res, &mission).starts_with("QGC WPL 110\n"));
}

/// Route lengths recorded from planner.js. The file is only present in a repository checkout.
#[test]
fn shared_cases_match_the_javascript_version() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../tests/parity/cases.txt");
    let Ok(text) = std::fs::read_to_string(path) else {
        return;
    };
    let mut count = 0;
    for line in text.lines().filter(|l| !l.is_empty() && !l.starts_with('#')) {
        count += 1;
        let mut tokens = line.split(' ');
        let mode = tokens.next().unwrap();
        let mut token = || tokens.next().unwrap();
        fn number<'a>(token: &mut impl FnMut() -> &'a str) -> f64 {
            token().parse().unwrap()
        }
        fn point<'a>(token: &mut impl FnMut() -> &'a str) -> GeoPoint {
            let lat = number(token);
            GeoPoint::new(lat, number(token))
        }
        fn ring<'a>(token: &mut impl FnMut() -> &'a str) -> Vec<GeoPoint> {
            let size = number(token) as usize;
            (0..size).map(|_| point(token)).collect()
        }
        let mut options = SurveyOptions {
            spacing: number(&mut token),
            clearance: number(&mut token),
            turnaround_distance: number(&mut token),
            grid_angle: number(&mut token),
            free_endpoints: mode != "default",
            ..SurveyOptions::default()
        };
        let home = point(&mut token);
        let expected = number(&mut token);
        if mode == "free-home" {
            options.home_position = Some(home);
            options.route_approach = true;
            options.route_return = true;
        }
        if mode == "free-pinned" {
            options.start_vertex_index = Some(0);
        }
        let polygon = ring(&mut token);
        let size = number(&mut token) as usize;
        let mut obstacles = Vec::new();
        for _ in 0..size {
            obstacles.push(if token() == "C" {
                let center = point(&mut token);
                Obstacle::circle(center, number(&mut token), "")
            } else {
                Obstacle::polygon(ring(&mut token), "")
            });
        }
        let result = plan_survey(&polygon, &obstacles, &options);
        assert_eq!(result.ok, expected > 0.0, "{mode}: {:?}", result.error);
        if expected > 0.0 {
            let total = result.stats.unwrap().total_distance;
            assert!((total - expected).abs() < 0.5, "{mode}: {total} instead of {expected}");
        }
    }
    assert_eq!(count, 24);
}

#[test]
fn obstacle_in_the_notch_of_a_concave_field() {
    let proj = LocalProjection::new(GeoPoint::new(39.0, 35.0));
    let g = |x: f64, y: f64| proj.to_geo(Point2D::new(x, y));
    let polygon = vec![
        g(0.0, 0.0),
        g(200.0, 0.0),
        g(200.0, 150.0),
        g(140.0, 150.0),
        g(140.0, 50.0),
        g(60.0, 50.0),
        g(60.0, 150.0),
        g(0.0, 150.0),
    ];
    let center = g(100.0, 100.0);
    for angle in [90.0, 60.0] {
        let opts = SurveyOptions {
            grid_angle: angle,
            spacing: 20.0,
            ..SurveyOptions::default()
        };
        let res = plan_survey(&polygon, &[Obstacle::circle(center, 15.0, "Mast")], &opts);
        assert!(res.ok && res.obstacle_avoidance_active, "{}", res.error);
        let coords: Vec<GeoPoint> = res.waypoints.iter().map(|w| w.coord).collect();
        assert_all_segments_clear_circle(&coords, center, 15.0, 1.95);
    }
}

#[test]
fn battery_legs_keep_clear_or_the_split_fails() {
    let proj = LocalProjection::new(GeoPoint::new(39.0, 35.0));
    let g = |x: f64, y: f64| proj.to_geo(Point2D::new(x, y));
    let polygon = vec![g(0.0, 0.0), g(300.0, 0.0), g(300.0, 300.0), g(0.0, 300.0)];
    let center = g(150.0, 150.0);
    let home = g(-20.0, -20.0);
    let obstacles = [Obstacle::circle(center, 40.0, "Mast")];
    for angle in [10.0, 30.0] {
        let opts = SurveyOptions {
            grid_angle: angle,
            spacing: 20.0,
            speed: 5.0,
            home_position: Some(home),
            route_approach: true,
            route_return: true,
            ..SurveyOptions::default()
        };
        let res = plan_survey(&polygon, &obstacles, &opts);
        for minutes in 5..=25 {
            let split = split_mission_by_battery(
                &res,
                &polygon,
                &obstacles,
                &opts,
                minutes as f64 * 60.0,
                20.0,
            );
            assert!(split.ok);
            for part in &split.missions {
                let mut path = vec![home];
                path.extend(part.waypoints.iter().map(|w| w.coord));
                path.push(home);
                assert_all_segments_clear_circle(&path, center, 40.0, 1.8);
            }
        }
    }
    let blocked = SurveyOptions {
        spacing: 20.0,
        home_position: Some(center),
        ..SurveyOptions::default()
    };
    let res = plan_survey(&polygon, &obstacles, &blocked);
    let split = split_mission_by_battery(&res, &polygon, &obstacles, &blocked, 900.0, 20.0);
    assert!(res.ok && !split.ok && split.missions.is_empty());
}
