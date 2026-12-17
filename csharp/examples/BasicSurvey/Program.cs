using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using SurveyObstaclePlanner;

var origin = new GeoPoint(37.9512, 32.5648);
var proj = new LocalProjection(origin);

var mission = new MissionInput
{
    Name = "konya-demo",
    SurveyPolygon = new[] { (0, 0), (240, 22), (255, -150), (25, -175), (-18, -80) }
        .Select(p => proj.ToGeo(new Point2D(p.Item1, p.Item2))).ToList(),
    Obstacles = new List<Obstacle>
    {
        new PolygonObstacle(
            new[] { (62, -45), (118, -40), (114, -84), (58, -88) }.Select(p => proj.ToGeo(new Point2D(p.Item1, p.Item2))),
            "Barn"),
        new CircleObstacle(proj.ToGeo(new Point2D(178.0, -96.0)), 22.0, "Tree"),
    },
    Options = new SurveyOptions
    {
        GridAngle = 5.0,
        Spacing = 18.0,
        TurnaroundDistance = 5.0,
        Clearance = 2.0,
        Altitude = 40.0,
        Speed = 6.0,
        HomePosition = proj.ToGeo(new Point2D(-45.0, -25.0)),
        RouteApproach = true,
        RouteReturn = true,
    },
};

OptimizationResult opt = SurveyPlanner.OptimizeSurvey(mission);
PlanStats s = opt.Result.Stats!;
CultureInfo inv = CultureInfo.InvariantCulture;
Console.WriteLine($"Optimal angle: {opt.BestAngle.ToString("F2", inv)} deg");
Console.WriteLine($"Total distance: {s.TotalDistance.ToString("F2", inv)} m (coverage: {s.CoverageDistance.ToString("F2", inv)} m)");
Console.WriteLine($"Waypoints: {s.WaypointCount} | Transects: {s.TransectCount}");
Console.WriteLine($"Estimated flight time: {s.EstimatedTimeSeconds.ToString("F2", inv)} s");
Console.WriteLine($"KML size: {MissionExporter.ExportKml(opt.Result, mission).Length} bytes");
