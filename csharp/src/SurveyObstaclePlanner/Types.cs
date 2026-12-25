using System;
using System.Collections.Generic;

namespace SurveyObstaclePlanner
{
    public static class PlannerConstants
    {
        // Must stay well above the integer grid in Area2D.cs (1e-5 m). Otherwise points on a border count as outside.
        public const double GeometryTolerance = 1e-4;
        public const double DefaultObstacleClearance = 2.0;
        public const double RoutingTolerance = 0.1;
        public const int CircleSides = 8;
        public const int MaxTransectCount = 1000;
    }

    public enum CoordType
    {
        Interior,
        InteriorHoverTrigger,
        SurveyEntry,
        SurveyExit,
        Turnaround,
    }

    public static class CoordTypeExtensions
    {
        public static string ToWireString(this CoordType type)
        {
            switch (type)
            {
                case CoordType.Interior: return "interior";
                case CoordType.InteriorHoverTrigger: return "interiorHoverTrigger";
                case CoordType.SurveyEntry: return "surveyEntry";
                case CoordType.SurveyExit: return "surveyExit";
                case CoordType.Turnaround: return "turnaround";
                default: return "interior";
            }
        }
    }

    public enum EntryLocation
    {
        TopLeft = 0,
        TopRight = 1,
        BottomLeft = 2,
        BottomRight = 3,
    }

    public readonly struct GeoPoint : IEquatable<GeoPoint>
    {
        public double Lat { get; }
        public double Lon { get; }
        public double? Alt { get; }

        public GeoPoint(double lat, double lon, double? alt = null)
        {
            Lat = lat;
            Lon = lon;
            Alt = alt;
        }

        public bool Equals(GeoPoint other) =>
            Lat.Equals(other.Lat) && Lon.Equals(other.Lon) && Nullable.Equals(Alt, other.Alt);

        public override bool Equals(object? obj) => obj is GeoPoint other && Equals(other);

        public override int GetHashCode()
        {
            unchecked
            {
                int hash = 17;
                hash = hash * 31 + Lat.GetHashCode();
                hash = hash * 31 + Lon.GetHashCode();
                hash = hash * 31 + (Alt?.GetHashCode() ?? 0);
                return hash;
            }
        }

        public static bool operator ==(GeoPoint left, GeoPoint right) => left.Equals(right);
        public static bool operator !=(GeoPoint left, GeoPoint right) => !left.Equals(right);
    }

    public readonly struct Point2D
    {
        public double X { get; }
        public double Y { get; }

        public Point2D(double x, double y)
        {
            X = x;
            Y = y;
        }

        public static Point2D operator +(Point2D a, Point2D b) => new Point2D(a.X + b.X, a.Y + b.Y);
        public static Point2D operator -(Point2D a, Point2D b) => new Point2D(a.X - b.X, a.Y - b.Y);
        public static Point2D operator *(Point2D a, double s) => new Point2D(a.X * s, a.Y * s);
    }

    public readonly struct Line2D
    {
        public Point2D A { get; }
        public Point2D B { get; }

        public Line2D(Point2D a, Point2D b)
        {
            A = a;
            B = b;
        }
    }

    public readonly struct Bounds2D
    {
        public double MinX { get; }
        public double MinY { get; }
        public double MaxX { get; }
        public double MaxY { get; }

        public Bounds2D(double minX, double minY, double maxX, double maxY)
        {
            MinX = minX;
            MinY = minY;
            MaxX = maxX;
            MaxY = maxY;
        }
    }

    public abstract class Obstacle
    {
        public string Name { get; set; } = string.Empty;
        public bool Inclusion { get; set; }
    }

    public sealed class PolygonObstacle : Obstacle
    {
        public List<GeoPoint> Vertices { get; set; } = new List<GeoPoint>();

        public PolygonObstacle() { }

        public PolygonObstacle(IEnumerable<GeoPoint> vertices, string name = "", bool inclusion = false)
        {
            Vertices = new List<GeoPoint>(vertices);
            Name = name;
            Inclusion = inclusion;
        }
    }

    public sealed class CircleObstacle : Obstacle
    {
        public GeoPoint Center { get; set; }
        public double Radius { get; set; }

        public CircleObstacle() { }

        public CircleObstacle(GeoPoint center, double radius, string name = "", bool inclusion = false)
        {
            Center = center;
            Radius = radius;
            Name = name;
            Inclusion = inclusion;
        }
    }

    public sealed class SurveyOptions
    {
        public double GridAngle { get; set; } = 0.0;
        public double Spacing { get; set; } = 20.0;
        public double TurnaroundDistance { get; set; } = 0.0;
        public double Clearance { get; set; } = PlannerConstants.DefaultObstacleClearance;
        public double BoundaryInset { get; set; } = 0.0;
        public List<double> VertexOffsets { get; set; } = new List<double>();
        public int? StartVertexIndex { get; set; }
        public EntryLocation EntryPoint { get; set; } = EntryLocation.TopLeft;
        public bool Refly90Degrees { get; set; }
        public bool FlyAlternateTransects { get; set; }
        public bool OptimizeOrder { get; set; } = true;
        /// <summary>Let the route around obstacles start and end at any survey line.</summary>
        public bool FreeEndpoints { get; set; }
        public bool HoverAndCapture { get; set; }
        public double TriggerDistance { get; set; } = 15.0;
        public double Altitude { get; set; } = 30.0;
        public double Speed { get; set; } = 5.0;
        public GeoPoint? HomePosition { get; set; }
        public bool RouteApproach { get; set; }
        public bool RouteReturn { get; set; }
        public bool AutoOptimize { get; set; }
        public double MinCoverageRatio { get; set; } = 0.95;

        public SurveyOptions Clone() => new SurveyOptions
        {
            GridAngle = GridAngle,
            Spacing = Spacing,
            TurnaroundDistance = TurnaroundDistance,
            Clearance = Clearance,
            BoundaryInset = BoundaryInset,
            VertexOffsets = new List<double>(VertexOffsets),
            StartVertexIndex = StartVertexIndex,
            EntryPoint = EntryPoint,
            Refly90Degrees = Refly90Degrees,
            FlyAlternateTransects = FlyAlternateTransects,
            OptimizeOrder = OptimizeOrder,
            FreeEndpoints = FreeEndpoints,
            HoverAndCapture = HoverAndCapture,
            TriggerDistance = TriggerDistance,
            Altitude = Altitude,
            Speed = Speed,
            HomePosition = HomePosition,
            RouteApproach = RouteApproach,
            RouteReturn = RouteReturn,
            AutoOptimize = AutoOptimize,
            MinCoverageRatio = MinCoverageRatio,
        };
    }

    public sealed class MissionInput
    {
        public List<GeoPoint> SurveyPolygon { get; set; } = new List<GeoPoint>();
        public List<Obstacle> Obstacles { get; set; } = new List<Obstacle>();
        public SurveyOptions Options { get; set; } = new SurveyOptions();
        public string Name { get; set; } = "survey-route";
    }

    public readonly struct TransectPoint
    {
        public GeoPoint Coord { get; }
        public CoordType CoordType { get; }

        public TransectPoint(GeoPoint coord, CoordType coordType)
        {
            Coord = coord;
            CoordType = coordType;
        }
    }

    public readonly struct PlannedWaypoint
    {
        public int Seq { get; }
        public GeoPoint Coord { get; }
        public CoordType CoordType { get; }
        public int TransectIndex { get; }
        public double Altitude { get; }

        public PlannedWaypoint(int seq, GeoPoint coord, CoordType coordType, int transectIndex, double altitude)
        {
            Seq = seq;
            Coord = coord;
            CoordType = coordType;
            TransectIndex = transectIndex;
            Altitude = altitude;
        }
    }

    public sealed class PlanStats
    {
        public int TransectCount { get; set; }
        public int WaypointCount { get; set; }
        public double TotalDistance { get; set; }
        public double CoverageDistance { get; set; }
        public double TransitDistance { get; set; }
        public double TransitionDistance { get; set; }
        public double RawSurveyAreaSqm { get; set; }
        public double SurveyAreaSqm { get; set; }
        public double EffectiveAreaSqm { get; set; }
        public int CameraShots { get; set; }
        public double HoverDelaySeconds { get; set; }
        public double EstimatedTimeSeconds { get; set; }
        public double? UnoptimizedDistance { get; set; }
        public double SavedBy2Opt { get; set; }
        public double SavedBy2OptPercent { get; set; }
    }

    public sealed class PlanResult
    {
        public bool Ok { get; set; }
        public string Error { get; set; } = string.Empty;
        public string ErrorCode { get; set; } = string.Empty;
        public bool ObstacleAvoidanceActive { get; set; }
        public List<List<TransectPoint>> Transects { get; set; } = new List<List<TransectPoint>>();
        public List<PlannedWaypoint> Waypoints { get; set; } = new List<PlannedWaypoint>();
        public List<(GeoPoint Start, GeoPoint End)> CoverageSegments { get; set; } = new List<(GeoPoint, GeoPoint)>();
        public List<(GeoPoint Start, GeoPoint End)> TransitSegments { get; set; } = new List<(GeoPoint, GeoPoint)>();
        public List<GeoPoint> ApproachPoints { get; set; } = new List<GeoPoint>();
        public List<GeoPoint> DeparturePoints { get; set; } = new List<GeoPoint>();
        public List<List<GeoPoint>> ExpandedObstacleRings { get; set; } = new List<List<GeoPoint>>();
        public List<List<GeoPoint>> EffectiveSurveyRings { get; set; } = new List<List<GeoPoint>>();
        public List<GeoPoint> AdjustedVertices { get; set; } = new List<GeoPoint>();
        public bool BoundaryAdjusted { get; set; }
        public int? StartVertexIndex { get; set; }
        public bool AutoOptimized { get; set; }
        public double? OptimalAngle { get; set; }
        public int EvaluatedCandidates { get; set; }
        public PlanStats? Stats { get; set; }
    }

    public sealed class OptimizeOptions
    {
        public int CoarseStep { get; set; } = 15;
        public int FineRadius { get; set; } = 7;
        public int FineStep { get; set; } = 1;
        public bool OptimizeEntry { get; set; } = true;
        public bool ClearStartVertex { get; set; }
        public double MinCoverageRatio { get; set; } = 0.95;
    }

    public sealed class OptimizationResult
    {
        public bool Ok { get; set; }
        public PlanResult Result { get; set; } = new PlanResult();
        public double BestAngle { get; set; }
        public EntryLocation BestEntryPoint { get; set; }
        public SurveyOptions BestOptions { get; set; } = new SurveyOptions();
        public double? BaselineDistance { get; set; }
        public double ImprovementMeters { get; set; }
        public double ImprovementPercent { get; set; }
        public int EvaluatedCandidates { get; set; }
    }

    public sealed class SimulationPoint
    {
        public int Index { get; set; }
        public GeoPoint Coord { get; set; }
        public string Label { get; set; } = string.Empty;
        public int Seq { get; set; }
        public CoordType CoordType { get; set; }
        public string Role { get; set; } = string.Empty;
        public double CumulativeDistance { get; set; }
        public double ArrivalTime { get; set; }
        public double DepartureTime { get; set; }
        public double HoldSeconds { get; set; }
    }

    public sealed class SimulationLeg
    {
        public int Index { get; set; }
        public SimulationPoint Start { get; set; } = new SimulationPoint();
        public SimulationPoint End { get; set; } = new SimulationPoint();
        public double Distance { get; set; }
        public double Bearing { get; set; }
        public string Phase { get; set; } = string.Empty;
        public double StartDistance { get; set; }
        public double EndDistance { get; set; }
        public double StartTime { get; set; }
        public double EndTime { get; set; }
    }

    public sealed class SimulationTrack
    {
        public List<SimulationPoint> Points { get; set; } = new List<SimulationPoint>();
        public List<SimulationLeg> Legs { get; set; } = new List<SimulationLeg>();
        public double Speed { get; set; } = 5.0;
        public double TotalDistance { get; set; }
        public double TotalTime { get; set; }
    }

    public sealed class SimulationSample
    {
        public GeoPoint Coord { get; set; }
        public double Bearing { get; set; }
        public string Phase { get; set; } = string.Empty;
        public bool Holding { get; set; }
        public int LegIndex { get; set; }
        public SimulationLeg Leg { get; set; } = new SimulationLeg();
        public double LegProgress { get; set; }
        public double TraveledDistance { get; set; }
        public double ElapsedTime { get; set; }
        public double Progress { get; set; }
        public SimulationPoint FromPoint { get; set; } = new SimulationPoint();
        public SimulationPoint ToPoint { get; set; } = new SimulationPoint();
    }

    public sealed class CameraPreset
    {
        public string Id { get; }
        public string Name { get; }
        public double SensorWidthMm { get; }
        public double SensorHeightMm { get; }
        public double FocalLengthMm { get; }
        public int ImageWidthPx { get; }
        public int ImageHeightPx { get; }

        public CameraPreset(string id, string name, double sensorWidthMm, double sensorHeightMm,
            double focalLengthMm, int imageWidthPx, int imageHeightPx)
        {
            Id = id;
            Name = name;
            SensorWidthMm = sensorWidthMm;
            SensorHeightMm = sensorHeightMm;
            FocalLengthMm = focalLengthMm;
            ImageWidthPx = imageWidthPx;
            ImageHeightPx = imageHeightPx;
        }
    }

    public sealed class CameraFootprintOptions
    {
        public string Preset { get; set; } = "mavic3e";
        public double Altitude { get; set; } = 30.0;
        public double? SensorWidthMm { get; set; }
        public double? SensorHeightMm { get; set; }
        public double? FocalLengthMm { get; set; }
        public int? ImageWidthPx { get; set; }
        public int? ImageHeightPx { get; set; }
        public double FrontOverlap { get; set; } = 80.0;
        public double SideOverlap { get; set; } = 70.0;
        public bool Landscape { get; set; } = true;
    }

    public sealed class CameraFootprint
    {
        public string Preset { get; set; } = string.Empty;
        public double Altitude { get; set; }
        public double SensorWidthMm { get; set; }
        public double SensorHeightMm { get; set; }
        public double FocalLengthMm { get; set; }
        public int ImageWidthPx { get; set; }
        public int ImageHeightPx { get; set; }
        public double FrontOverlap { get; set; }
        public double SideOverlap { get; set; }
        public bool Landscape { get; set; }
        public double FootprintWidthM { get; set; }
        public double FootprintHeightM { get; set; }
        public double GsdCmPerPx { get; set; }
        public double Spacing { get; set; }
        public double TriggerDistance { get; set; }
    }

    public sealed class BatteryMissionPart
    {
        public int Index { get; set; }
        public string Color { get; set; } = string.Empty;
        public GeoPoint HomePosition { get; set; }
        public PlanResult Result { get; set; } = new PlanResult();
        public List<List<TransectPoint>> Transects { get; set; } = new List<List<TransectPoint>>();
        public List<PlannedWaypoint> Waypoints { get; set; } = new List<PlannedWaypoint>();
        public List<(GeoPoint Start, GeoPoint End)> CoverageSegments { get; set; } = new List<(GeoPoint, GeoPoint)>();
        public List<(GeoPoint Start, GeoPoint End)> TransitSegments { get; set; } = new List<(GeoPoint, GeoPoint)>();
        public List<GeoPoint> ApproachPoints { get; set; } = new List<GeoPoint>();
        public List<GeoPoint> DeparturePoints { get; set; } = new List<GeoPoint>();
        public double TotalDistance { get; set; }
        public double CoverageDistance { get; set; }
        public double EstimatedTimeSeconds { get; set; }
        public int WaypointCount { get; set; }
        public int TransectCount { get; set; }
        public int CameraShots { get; set; }
    }

    public sealed class BatterySplitResult
    {
        public bool Ok { get; set; }
        public int BatteryCount { get; set; }
        public double MaxFlightTimeSec { get; set; }
        public double ReservePercent { get; set; }
        public double UsableTimeSec { get; set; }
        public List<BatteryMissionPart> Missions { get; set; } = new List<BatteryMissionPart>();
    }
}
