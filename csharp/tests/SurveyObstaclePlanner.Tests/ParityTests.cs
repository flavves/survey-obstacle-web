using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Xunit;

namespace SurveyObstaclePlanner.Tests
{
    public sealed class ParityTests
    {
        private static (GeoPoint Origin, List<GeoPoint> Polygon) MakeSquareField()
        {
            var origin = new GeoPoint(47.397742, 8.545594);
            GeoPoint p0 = origin;
            GeoPoint p1 = GeoMath.AtDistanceAndAzimuth(p0, 100.0, 90.0);
            GeoPoint p2 = GeoMath.AtDistanceAndAzimuth(p1, 100.0, 180.0);
            GeoPoint p3 = GeoMath.AtDistanceAndAzimuth(p2, 100.0, 270.0);
            return (origin, new List<GeoPoint> { p0, p1, p2, p3 });
        }

        private static List<GeoPoint> LocalRectToGeo(GeoPoint origin, double left, double top, double width, double height)
        {
            var proj = new LocalProjection(origin);
            return new List<GeoPoint>
            {
                proj.ToGeo(new Point2D(left, top)),
                proj.ToGeo(new Point2D(left + width, top)),
                proj.ToGeo(new Point2D(left + width, top + height)),
                proj.ToGeo(new Point2D(left, top + height)),
            };
        }

        private static void AssertAllSegmentsClearRect(
            IReadOnlyList<GeoPoint> coords, GeoPoint origin, double left, double top, double width, double height, double minClearance = 1.95)
        {
            var proj = new LocalProjection(origin);
            for (int i = 1; i < coords.Count; i++)
            {
                Point2D a = proj.ToLocal(coords[i - 1]);
                Point2D b = proj.ToLocal(coords[i]);
                double dist = Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
                int steps = Math.Max(1, (int)Math.Ceiling(dist / 0.25));
                for (int s = 0; s <= steps; s++)
                {
                    double t = (double)s / steps;
                    double px = a.X + (b.X - a.X) * t;
                    double py = a.Y + (b.Y - a.Y) * t;
                    double dx = Math.Max(Math.Max(left - px, px - (left + width)), 0.0);
                    double dy = Math.Max(Math.Max(top - py, py - (top + height)), 0.0);
                    double clearance = Math.Sqrt(dx * dx + dy * dy);
                    Assert.True(clearance >= minClearance, $"Segment entered rect clearance: {clearance:F3} m");
                }
            }
        }

        private static void AssertAllSegmentsClearCircle(
            IReadOnlyList<GeoPoint> coords, GeoPoint center, double radius, double minClearance = 1.95)
        {
            for (int i = 1; i < coords.Count; i++)
            {
                GeoPoint a = coords[i - 1];
                GeoPoint b = coords[i];
                double dist = GeoMath.Distance(a, b);
                double az = GeoMath.Azimuth(a, b);
                int steps = Math.Max(1, (int)Math.Ceiling(dist / 0.25));
                for (int s = 0; s <= steps; s++)
                {
                    GeoPoint pt = s == 0 ? a : (s == steps ? b : GeoMath.AtDistanceAndAzimuth(a, dist * s / steps, az));
                    double d = GeoMath.Distance(pt, center);
                    Assert.True(d >= radius + minClearance, $"Segment entered circle clearance: d={d:F3} m");
                }
            }
        }

        [Theory]
        [InlineData(90.0)]
        [InlineData(60.0)]
        public void ObstacleInTheNotchOfAConcaveField(double angle)
        {
            var proj = new LocalProjection(new GeoPoint(39.0, 35.0));
            GeoPoint G(double x, double y) => proj.ToGeo(new Point2D(x, y));
            var polygon = new List<GeoPoint>
            {
                G(0, 0), G(200, 0), G(200, 150), G(140, 150), G(140, 50), G(60, 50), G(60, 150), G(0, 150),
            };
            GeoPoint center = G(100, 100);
            PlanResult res = SurveyPlanner.PlanSurvey(polygon, new Obstacle[] { new CircleObstacle(center, 15.0) },
                new SurveyOptions { GridAngle = angle, Spacing = 20.0 });
            Assert.True(res.Ok, res.Error);
            Assert.True(res.ObstacleAvoidanceActive);
            AssertAllSegmentsClearCircle(res.Waypoints.Select(w => w.Coord).ToList(), center, 15.0);
        }

        [Fact]
        public void BatteryLegsKeepClearOrTheSplitFails()
        {
            var proj = new LocalProjection(new GeoPoint(39.0, 35.0));
            GeoPoint G(double x, double y) => proj.ToGeo(new Point2D(x, y));
            var polygon = new List<GeoPoint> { G(0, 0), G(300, 0), G(300, 300), G(0, 300) };
            GeoPoint center = G(150, 150);
            GeoPoint home = G(-20, -20);
            var obstacles = new Obstacle[] { new CircleObstacle(center, 40.0) };
            foreach (double angle in new[] { 10.0, 30.0 })
            {
                var options = new SurveyOptions
                {
                    GridAngle = angle, Spacing = 20.0, Speed = 5.0, HomePosition = home, RouteApproach = true, RouteReturn = true,
                };
                PlanResult res = SurveyPlanner.PlanSurvey(polygon, obstacles, options);
                for (int minutes = 5; minutes <= 25; minutes++)
                {
                    BatterySplitResult split = SurveyPlanner.SplitMissionByBattery(res, polygon, obstacles, options, minutes * 60.0);
                    Assert.True(split.Ok);
                    foreach (BatteryMissionPart part in split.Missions)
                    {
                        var path = new List<GeoPoint> { home };
                        path.AddRange(part.Waypoints.Select(w => w.Coord));
                        path.Add(home);
                        AssertAllSegmentsClearCircle(path, center, 40.0, 1.8);
                    }
                }
            }
            var blocked = new SurveyOptions { Spacing = 20.0, HomePosition = center };
            PlanResult plan = SurveyPlanner.PlanSurvey(polygon, obstacles, blocked);
            BatterySplitResult failed = SurveyPlanner.SplitMissionByBattery(plan, polygon, obstacles, blocked);
            Assert.True(plan.Ok);
            Assert.False(failed.Ok);
            Assert.Empty(failed.Missions);
        }

        [Fact]
        public void PolygonObstacleClearance()
        {
            var (origin, poly) = MakeSquareField();
            Obstacle obs = new PolygonObstacle(LocalRectToGeo(origin, 35, -65, 30, 30), "Box");
            PlanResult res = SurveyPlanner.PlanSurvey(poly, new[] { obs }, new SurveyOptions { Spacing = 15.0, Clearance = 2.0 });
            Assert.True(res.Ok, res.Error);
            Assert.True(res.ObstacleAvoidanceActive);
            AssertAllSegmentsClearRect(res.Waypoints.Select(w => w.Coord).ToList(), origin, 35, -65, 30, 30);
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(30.0)]
        [InlineData(45.0)]
        [InlineData(90.0)]
        [InlineData(135.0)]
        public void CircularObstacleRotatedGrid(double angle)
        {
            var (origin, poly) = MakeSquareField();
            var proj = new LocalProjection(origin);
            GeoPoint center = proj.ToGeo(new Point2D(50.0, -50.0));
            Obstacle obs = new CircleObstacle(center, 15.0, "Tower");
            PlanResult res = SurveyPlanner.PlanSurvey(poly, new[] { obs }, new SurveyOptions
            {
                GridAngle = angle,
                Spacing = 18.0,
                TurnaroundDistance = 10.0,
                Refly90Degrees = angle == 45.0,
            });
            Assert.True(res.Ok, res.Error);
            AssertAllSegmentsClearCircle(res.Waypoints.Select(w => w.Coord).ToList(), center, 15.0);
        }

        [Fact]
        public void LongBarrier2OptParity()
        {
            var (origin, poly) = MakeSquareField();
            Obstacle obs = new PolygonObstacle(LocalRectToGeo(origin, 10, -60, 80, 20), "Barrier");
            foreach (EntryLocation entry in new[] { EntryLocation.TopLeft, EntryLocation.TopRight, EntryLocation.BottomLeft, EntryLocation.BottomRight })
            {
                PlanResult res = SurveyPlanner.PlanSurvey(poly, new[] { obs }, new SurveyOptions
                {
                    Spacing = 10.0,
                    EntryPoint = entry,
                    OptimizeOrder = true,
                });
                Assert.True(res.Ok, res.Error);
                Assert.NotNull(res.Stats);
                AssertAllSegmentsClearRect(res.Waypoints.Select(w => w.Coord).ToList(), origin, 10, -60, 80, 20);
                Assert.True(res.Stats!.TotalDistance < 1105.0);
                Assert.True(res.Stats.SavedBy2Opt > 250.0);
                Assert.InRange(res.Stats.CoverageDistance, 801.4, 811.4);
            }
        }

        [Fact]
        public void BlockedAreaReturnsNoSafePath()
        {
            var (origin, poly) = MakeSquareField();
            Obstacle blocker = new PolygonObstacle(LocalRectToGeo(origin, -10, -60, 120, 20), "Wall");
            PlanResult res = SurveyPlanner.PlanSurvey(poly, new[] { blocker }, new SurveyOptions { Spacing = 20.0 });
            Assert.False(res.Ok);
            Assert.Equal("noSafePath", res.ErrorCode);
        }

        [Fact]
        public void KonyaOptimizeAndSimulationParity()
        {
            var origin = new GeoPoint(37.9512, 32.5648);
            var proj = new LocalProjection(origin);
            var poly = new[] { (0, 0), (240, 22), (255, -150), (25, -175), (-18, -80) }
                .Select(p => proj.ToGeo(new Point2D(p.Item1, p.Item2))).ToList();
            GeoPoint tree = proj.ToGeo(new Point2D(178.0, -96.0));
            var obstacles = new Obstacle[]
            {
                new PolygonObstacle(
                    new[] { (62, -45), (118, -40), (114, -84), (58, -88) }.Select(p => proj.ToGeo(new Point2D(p.Item1, p.Item2))),
                    "Barn"),
                new CircleObstacle(tree, 22.0, "Tree"),
            };
            var opts = new SurveyOptions
            {
                GridAngle = 5.0,
                Spacing = 18.0,
                TurnaroundDistance = 5.0,
                Clearance = 2.0,
                Speed = 6.0,
                HomePosition = proj.ToGeo(new Point2D(-45.0, -25.0)),
                RouteApproach = true,
                RouteReturn = true,
            };

            OptimizationResult opt = SurveyPlanner.OptimizeSurvey(poly, obstacles, opts);
            Assert.True(opt.Ok);
            Assert.Equal(87.0, opt.BestAngle);
            Assert.NotNull(opt.Result.Stats);
            Assert.InRange(opt.Result.Stats!.TotalDistance, 3023.86, 3027.86);
            Assert.True(opt.ImprovementMeters > 200.0);

            SimulationTrack? sim = SurveyPlanner.BuildSimulationTrack(opt.Result, opt.BestOptions);
            Assert.NotNull(sim);
            Assert.True(Math.Abs(opt.Result.Stats.TotalDistance - sim!.TotalDistance) < 1e-4);
            Assert.True(Math.Abs(opt.Result.Stats.EstimatedTimeSeconds - sim.TotalTime) < 1e-4);
            AssertAllSegmentsClearCircle(opt.Result.Waypoints.Select(w => w.Coord).ToList(), tree, 22.0);
        }

        [Fact]
        public void CoverageCompletenessGuard()
        {
            var proj = new LocalProjection(new GeoPoint(47.397742, 8.545594));
            var rect = new[] { (0, 0), (60, 0), (60, -100), (0, -100) }
                .Select(p => proj.ToGeo(new Point2D(p.Item1, p.Item2))).ToList();
            var opts = new SurveyOptions { Spacing = 35.0, Clearance = 2.0 };

            OptimizationResult unguarded = SurveyPlanner.OptimizeSurvey(rect, null, opts, new OptimizeOptions { MinCoverageRatio = 0.0 });
            OptimizationResult guarded = SurveyPlanner.OptimizeSurvey(rect, null, opts, new OptimizeOptions { MinCoverageRatio = 0.95 });

            double expectedCov = guarded.Result.Stats!.EffectiveAreaSqm / opts.Spacing;
            Assert.True(unguarded.Result.Stats!.CoverageDistance < expectedCov * 0.85);
            Assert.True(guarded.Result.Stats.CoverageDistance >= expectedCov * 0.95 - 1e-3);
        }

        [Fact]
        public void BoundaryInsetCameraBatteryAndExporters()
        {
            var (_, poly) = MakeSquareField();
            PlanResult shrunk = SurveyPlanner.PlanSurvey(poly, null, new SurveyOptions { Spacing = 15.0, BoundaryInset = 10.0 });
            Assert.True(shrunk.Ok);
            Assert.InRange(shrunk.Stats!.SurveyAreaSqm, 6365.0, 6435.0);

            PlanResult collapsed = SurveyPlanner.PlanSurvey(poly, null, new SurveyOptions { BoundaryInset = 60.0 });
            Assert.False(collapsed.Ok);
            Assert.Equal("insetCollapsed", collapsed.ErrorCode);

            CameraFootprint fp = SurveyPlanner.ComputeCameraFootprint(new CameraFootprintOptions
            {
                Preset = "mavic3e",
                Altitude = 60.0,
                FrontOverlap = 80.0,
                SideOverlap = 70.0,
            });
            Assert.InRange(fp.GsdCmPerPx, 1.5, 1.7);
            Assert.InRange(fp.Spacing, 24.0, 27.0);

            var proj = new LocalProjection(new GeoPoint(37.8715, 32.4846));
            GeoPoint circleCenter = proj.ToGeo(new Point2D(130.0, -95.0));
            var mission = new MissionInput
            {
                Name = "csharp-export-test",
                SurveyPolygon = new[] { (0, 0), (250, 12), (265, -175), (10, -190) }
                    .Select(p => proj.ToGeo(new Point2D(p.Item1, p.Item2))).ToList(),
                Obstacles = new List<Obstacle> { new CircleObstacle(circleCenter, 22.0, "Tower") },
                Options = new SurveyOptions
                {
                    Spacing = 15.0,
                    Speed = 6.0,
                    Altitude = 40.0,
                    HomePosition = proj.ToGeo(new Point2D(-35.0, -25.0)),
                    RouteApproach = true,
                    RouteReturn = true,
                },
            };

            PlanResult res = SurveyPlanner.PlanSurvey(mission);
            Assert.True(res.Ok);

            BatterySplitResult split = SurveyPlanner.SplitMissionByBattery(
                res, mission.SurveyPolygon, mission.Obstacles, mission.Options, 180.0, 20.0);
            Assert.True(split.Ok && split.BatteryCount >= 3);
            Assert.Equal(res.Stats!.TransectCount, split.Missions.Sum(m => m.TransectCount));
            foreach (BatteryMissionPart part in split.Missions)
            {
                AssertAllSegmentsClearCircle(part.Waypoints.Select(w => w.Coord).ToList(), circleCenter, 22.0, 1.9);
            }

            Assert.Contains("Flight Path", MissionExporter.ExportKml(res, mission));
            Assert.Contains("\"FeatureCollection\"", MissionExporter.ExportGeoJson(res, mission));
            Assert.Contains("\"fileType\": \"Plan\"", MissionExporter.ExportQgcPlan(res, mission));
            Assert.StartsWith("QGC WPL 110\n", MissionExporter.ExportWaypoints(res, mission));
        }

        /// <summary>Route lengths recorded from planner.js in tests/parity/cases.txt.</summary>
        [Fact]
        public void SharedCasesMatchTheJavaScriptVersion()
        {
            DirectoryInfo? folder = new DirectoryInfo(AppContext.BaseDirectory);
            while (folder != null && !File.Exists(Path.Combine(folder.FullName, "tests", "parity", "cases.txt")))
            {
                folder = folder.Parent;
            }
            Assert.NotNull(folder);
            int count = 0;
            foreach (string line in File.ReadLines(Path.Combine(folder!.FullName, "tests", "parity", "cases.txt")))
            {
                if (line.Length == 0 || line[0] == '#') continue;
                count++;
                string[] tokens = line.Split(' ');
                int at = 1;
                double Number() => double.Parse(tokens[at++], CultureInfo.InvariantCulture);
                GeoPoint Point()
                {
                    double lat = Number();
                    return new GeoPoint(lat, Number());
                }
                List<GeoPoint> Ring() => Enumerable.Range(0, (int)Number()).Select(_ => Point()).ToList();

                string mode = tokens[0];
                var options = new SurveyOptions
                {
                    Spacing = Number(),
                    Clearance = Number(),
                    TurnaroundDistance = Number(),
                    GridAngle = Number(),
                    FreeEndpoints = mode != "default",
                };
                GeoPoint home = Point();
                double expected = Number();
                if (mode == "free-home")
                {
                    options.HomePosition = home;
                    options.RouteApproach = true;
                    options.RouteReturn = true;
                }
                if (mode == "free-pinned") options.StartVertexIndex = 0;
                List<GeoPoint> polygon = Ring();
                var obstacles = new List<Obstacle>();
                for (int left = (int)Number(); left > 0; left--)
                {
                    if (tokens[at++] == "C")
                    {
                        GeoPoint center = Point();
                        obstacles.Add(new CircleObstacle(center, Number()));
                    }
                    else
                    {
                        obstacles.Add(new PolygonObstacle(Ring()));
                    }
                }
                PlanResult result = SurveyPlanner.PlanSurvey(polygon, obstacles, options);
                Assert.True(result.Ok == expected > 0, $"{mode}: {result.Error}");
                if (expected > 0) Assert.InRange(result.Stats!.TotalDistance, expected - 0.5, expected + 0.5);
            }
            Assert.Equal(24, count);
        }
    }
}
