use survey_obstacle_planner::{
    export_kml, optimize_mission, GeoPoint, LocalProjection, MissionInput, Obstacle,
    OptimizeOptions, Point2D, SurveyOptions,
};

fn main() {
    let origin = GeoPoint::new(37.9512, 32.5648);
    let proj = LocalProjection::new(origin);

    let mission = MissionInput {
        name: "konya-demo".to_string(),
        survey_polygon: [
            (0.0, 0.0),
            (240.0, 22.0),
            (255.0, -150.0),
            (25.0, -175.0),
            (-18.0, -80.0),
        ]
        .iter()
        .map(|&(x, y)| proj.to_geo(Point2D::new(x, y)))
        .collect(),
        obstacles: vec![
            Obstacle::polygon(
                [(62.0, -45.0), (118.0, -40.0), (114.0, -84.0), (58.0, -88.0)]
                    .iter()
                    .map(|&(x, y)| proj.to_geo(Point2D::new(x, y)))
                    .collect(),
                "Barn",
            ),
            Obstacle::circle(proj.to_geo(Point2D::new(178.0, -96.0)), 22.0, "Tree"),
        ],
        options: SurveyOptions {
            grid_angle: 5.0,
            spacing: 18.0,
            turnaround_distance: 5.0,
            clearance: 2.0,
            altitude: 40.0,
            speed: 6.0,
            home_position: Some(proj.to_geo(Point2D::new(-45.0, -25.0))),
            route_approach: true,
            route_return: true,
            ..SurveyOptions::default()
        },
    };

    let opt = optimize_mission(&mission, &OptimizeOptions::default());
    let s = opt.result.stats.as_ref().expect("planning failed");
    println!("Optimal angle: {:.2} deg", opt.best_angle);
    println!(
        "Total distance: {:.2} m (coverage: {:.2} m)",
        s.total_distance, s.coverage_distance
    );
    println!(
        "Waypoints: {} | Transects: {}",
        s.waypoint_count, s.transect_count
    );
    println!("Estimated flight time: {:.2} s", s.estimated_time_seconds);
    println!("KML size: {} bytes", export_kml(&opt.result, &mission).len());
}
