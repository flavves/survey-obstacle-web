// Ökmen Algorithm by Batuhan Ökmen. See ALGORITHM.md in the repository.
// Base grid generation is ported from QGroundControl's SurveyComplexItem.
using System;
using System.Collections.Generic;
using System.Linq;

namespace SurveyObstaclePlanner
{
    public readonly struct CoverageSegment
    {
        public Line2D Coverage { get; }
        public Line2D Flight { get; }

        public CoverageSegment(Line2D coverage, Line2D flight)
        {
            Coverage = coverage;
            Flight = flight;
        }
    }

    public sealed class SurveyPathPlanner
    {
        private readonly Area2D _area;
        private readonly List<Line2D> _edges = new List<Line2D>();
        private readonly List<Point2D> _vertices = new List<Point2D>();
        private List<List<(int Target, double Cost)>> _graph = new List<List<(int, double)>>();
        private bool _graphBuilt;

        public SurveyPathPlanner(Area2D area)
        {
            _area = area;
            foreach (List<Point2D> ring in area.Rings())
            {
                int n = ring.Count;
                for (int i = 0; i < n; i++)
                {
                    Point2D p1 = ring[i];
                    Point2D p2 = ring[(i + 1) % n];
                    if (SurveyPlanner.PtDist(p1, p2) > PlannerConstants.GeometryTolerance)
                    {
                        _edges.Add(new Line2D(p1, p2));
                        if (!HasVertex(p1))
                        {
                            _vertices.Add(p1);
                        }
                    }
                }
            }
        }

        private bool HasVertex(Point2D pt)
        {
            for (int i = 0; i < _vertices.Count; i++)
            {
                if (SurveyPlanner.PtDist(_vertices[i], pt) < PlannerConstants.GeometryTolerance) return true;
            }
            return false;
        }

        private bool Contains(Point2D pt)
        {
            if (_area.Contains(pt)) return true;
            for (int i = 0; i < _edges.Count; i++)
            {
                if (SurveyPlanner.DistanceToSegment(pt, _edges[i]) < PlannerConstants.GeometryTolerance) return true;
            }
            return false;
        }

        public List<Line2D> Clip(Line2D line)
        {
            var result = new List<Line2D>();
            Point2D direction = line.B - line.A;
            double lengthSq = SurveyPlanner.PtDot(direction, direction);
            if (lengthSq < PlannerConstants.GeometryTolerance * PlannerConstants.GeometryTolerance)
            {
                return result;
            }

            var parameters = new List<double> { 0.0, 1.0 };
            void AddParam(Point2D pt)
            {
                double t = SurveyPlanner.PtDot(pt - line.A, direction) / lengthSq;
                if (t > 0.0 && t < 1.0) parameters.Add(t);
            }

            for (int i = 0; i < _edges.Count; i++)
            {
                Line2D edge = _edges[i];
                Point2D? hit = SurveyPlanner.SegmentIntersection(line, edge);
                if (hit.HasValue)
                {
                    AddParam(hit.Value);
                }
                else
                {
                    if (SurveyPlanner.DistanceToSegment(edge.A, line) < PlannerConstants.GeometryTolerance) AddParam(edge.A);
                    if (SurveyPlanner.DistanceToSegment(edge.B, line) < PlannerConstants.GeometryTolerance) AddParam(edge.B);
                }
            }

            parameters.Sort();
            double paramTol = PlannerConstants.GeometryTolerance / Math.Sqrt(lengthSq);
            var uniqueParams = new List<double>(parameters.Count) { parameters[0] };
            for (int i = 1; i < parameters.Count; i++)
            {
                if (Math.Abs(parameters[i] - uniqueParams[uniqueParams.Count - 1]) >= paramTol)
                {
                    uniqueParams.Add(parameters[i]);
                }
            }

            for (int i = 1; i < uniqueParams.Count; i++)
            {
                Point2D mid = SurveyPlanner.LinePointAt(line, (uniqueParams[i - 1] + uniqueParams[i]) * 0.5);
                if (Contains(mid))
                {
                    var part = new Line2D(
                        SurveyPlanner.LinePointAt(line, uniqueParams[i - 1]),
                        SurveyPlanner.LinePointAt(line, uniqueParams[i])
                    );
                    if (result.Count > 0 && SurveyPlanner.PtDist(result[result.Count - 1].B, part.A) < PlannerConstants.GeometryTolerance)
                    {
                        result[result.Count - 1] = new Line2D(result[result.Count - 1].A, part.B);
                    }
                    else
                    {
                        result.Add(part);
                    }
                }
            }
            return result;
        }

        private bool IsClear(Line2D line)
        {
            if (SurveyPlanner.LineLen(line) < PlannerConstants.GeometryTolerance) return Contains(line.A);
            List<Line2D> parts = Clip(line);
            return parts.Count == 1
                && SurveyPlanner.PtDist(parts[0].A, line.A) < PlannerConstants.GeometryTolerance
                && SurveyPlanner.PtDist(parts[0].B, line.B) < PlannerConstants.GeometryTolerance;
        }

        private void BuildGraph()
        {
            int n = _vertices.Count;
            _graph = new List<List<(int, double)>>(n);
            for (int i = 0; i < n; i++) _graph.Add(new List<(int, double)>());
            for (int i = 0; i < n; i++)
            {
                Point2D vi = _vertices[i];
                for (int j = i + 1; j < n; j++)
                {
                    Point2D vj = _vertices[j];
                    if (IsClear(new Line2D(vi, vj)))
                    {
                        double dist = SurveyPlanner.PtDist(vi, vj);
                        _graph[i].Add((j, dist));
                        _graph[j].Add((i, dist));
                    }
                }
            }
            _graphBuilt = true;
        }

        public List<Point2D> ShortestPath(Point2D start, Point2D end)
        {
            if (IsClear(new Line2D(start, end)))
            {
                return new List<Point2D> { start, end };
            }
            if (!_graphBuilt) BuildGraph();

            int n = _vertices.Count;
            double[] distances = new double[n];
            double[] toEnd = new double[n];
            int[] previous = new int[n];
            bool[] visited = new bool[n];
            for (int i = 0; i < n; i++)
            {
                distances[i] = double.PositiveInfinity;
                toEnd[i] = double.PositiveInfinity;
                previous[i] = -1;
            }

            for (int i = 0; i < n; i++)
            {
                if (IsClear(new Line2D(start, _vertices[i]))) distances[i] = SurveyPlanner.PtDist(start, _vertices[i]);
                if (IsClear(new Line2D(_vertices[i], end))) toEnd[i] = SurveyPlanner.PtDist(_vertices[i], end);
            }

            double bestDistance = double.PositiveInfinity;
            int goal = -1;
            for (int iter = 0; iter < n; iter++)
            {
                int current = -1;
                for (int i = 0; i < n; i++)
                {
                    if (!visited[i] && (current < 0 || distances[i] < distances[current]))
                    {
                        current = i;
                    }
                }
                if (current < 0 || double.IsInfinity(distances[current]) || distances[current] >= bestDistance)
                {
                    break;
                }
                visited[current] = true;
                if (distances[current] + toEnd[current] < bestDistance)
                {
                    bestDistance = distances[current] + toEnd[current];
                    goal = current;
                }
                foreach (var (nxt, cost) in _graph[current])
                {
                    double cand = distances[current] + cost;
                    if (cand < distances[nxt])
                    {
                        distances[nxt] = cand;
                        previous[nxt] = current;
                    }
                }
            }

            if (goal < 0) return new List<Point2D>();
            var result = new List<Point2D> { end };
            for (int idx = goal; idx >= 0; idx = previous[idx])
            {
                result.Add(_vertices[idx]);
            }
            result.Add(start);
            result.Reverse();
            return result;
        }

        public List<CoverageSegment> OptimizeOrder(IReadOnlyList<CoverageSegment> segments) =>
            OptimizeOrder(segments, false, null, null);

        /// <summary>
        /// With <paramref name="freeEnds"/> the route may start and end at any segment. The optional points add the
        /// straight distance to the first and from the last segment, such as the legs to Home.
        /// </summary>
        public List<CoverageSegment> OptimizeOrder(
            IReadOnlyList<CoverageSegment> segments, bool freeEnds, Point2D? approachFrom, Point2D? returnTo)
        {
            if (segments.Count < (freeEnds ? 2 : 4)) return new List<CoverageSegment>(segments);

            var sweepOrder = new int[segments.Count];
            var sweeps = new int[segments.Count];
            int sweep = 0;
            for (int i = 0; i < segments.Count; i++)
            {
                sweepOrder[i] = i * 2;
                if (i > 0)
                {
                    Point2D prevVec = segments[i - 1].Coverage.B - segments[i - 1].Coverage.A;
                    Point2D currVec = segments[i].Coverage.B - segments[i].Coverage.A;
                    if (Math.Abs(SurveyPlanner.PtDot(prevVec, currVec)) <
                        0.5 * SurveyPlanner.LineLen(segments[i - 1].Coverage) * SurveyPlanner.LineLen(segments[i].Coverage))
                    {
                        sweep++;
                    }
                }
                sweeps[i] = sweep;
            }

            Point2D Endpoint(int index)
            {
                CoverageSegment seg = segments[index >> 1];
                return (index & 1) != 0 ? seg.Flight.B : seg.Flight.A;
            }

            var distCache = new Dictionary<ulong, double>();
            double Distance(int src, int dst)
            {
                uint a = (uint)Math.Min(src, dst);
                uint b = (uint)Math.Max(src, dst);
                ulong key = ((ulong)a << 32) | b;
                if (distCache.TryGetValue(key, out double cached)) return cached;
                List<Point2D> path = ShortestPath(Endpoint(src), Endpoint(dst));
                double len = double.PositiveInfinity;
                if (path.Count > 0)
                {
                    len = 0.0;
                    for (int k = 1; k < path.Count; k++) len += SurveyPlanner.PtDist(path[k - 1], path[k]);
                }
                distCache[key] = len;
                return len;
            }

            double Straight(int src, int dst) => SurveyPlanner.PtDist(Endpoint(src), Endpoint(dst));

            const int outside = -1; // the open side of the first and last segment
            double Leg(Func<int, int, double> measure, int src, int dst)
            {
                if (src == outside) return approachFrom.HasValue ? SurveyPlanner.PtDist(approachFrom.Value, Endpoint(dst)) : 0.0;
                if (dst == outside) return returnTo.HasValue ? SurveyPlanner.PtDist(Endpoint(src), returnTo.Value) : 0.0;
                return measure(src, dst);
            }
            Func<int, int, double> routed = Distance;
            Func<int, int, double> direct = Straight;

            const double tolerance = PlannerConstants.RoutingTolerance;
            const int maxPasses = 4;
            const int searchWindow = 64;
            const int maxMoved = 3;
            int count = sweepOrder.Length;
            int ExitBefore(int[] order, int i) => i > 0 ? order[i - 1] ^ 1 : outside;
            int EntryAt(int[] order, int i) => i < count ? order[i] : outside;
            int SweepOf(int index) => sweeps[index >> 1];
            void FlipRun(int[] order, int start, int length)
            {
                Array.Reverse(order, start, length);
                for (int k = start; k < start + length; k++) order[k] ^= 1;
            }

            // Reverse [first..last] and flip each segment's direction bit where that shortens the route.
            bool ReversePass(int[] order, bool open)
            {
                int lowest = open ? 0 : 1;
                int highest = count - (open ? 1 : 2);
                bool improved = false;
                for (int first = lowest; first <= highest; first++)
                {
                    int before = ExitBefore(order, first);
                    int start = order[first];
                    int lastCand = Math.Min(first + searchWindow, highest);
                    for (int last = first; last <= lastCand; last++)
                    {
                        if (SweepOf(order[last]) != SweepOf(start)) break;
                        int end = order[last] ^ 1;
                        int after = EntryAt(order, last + 1);
                        double original = Leg(routed, before, start) + Leg(routed, end, after);
                        if (Leg(direct, before, end) + Leg(direct, start, after) + tolerance >= original ||
                            Leg(routed, before, end) + Leg(routed, start, after) + tolerance >= original)
                        {
                            continue;
                        }
                        FlipRun(order, first, last - first + 1);
                        improved = true;
                        break;
                    }
                }
                return improved;
            }

            // Move a short run of segments to another gap of the same sweep, either way round.
            bool TryMove(int[] order, int first, int length)
            {
                int past = first + length;
                int sweepIndex = SweepOf(order[first]);
                if (past > count || SweepOf(order[past - 1]) != sweepIndex) return false;
                int before = ExitBefore(order, first);
                int start = order[first];
                int end = order[past - 1] ^ 1;
                int after = EntryAt(order, past);
                if (before == outside && after == outside) return false;
                double around = Leg(routed, before, start) + Leg(routed, end, after);
                double closed = Leg(routed, before, after);
                if (closed + tolerance >= around) return false;
                int stop = Math.Min(count, past + searchWindow);
                for (int gap = Math.Max(0, first - searchWindow); gap <= stop; gap++)
                {
                    if (gap >= first && gap <= past) continue;
                    int left = ExitBefore(order, gap);
                    int right = EntryAt(order, gap);
                    if ((left == outside || SweepOf(left) != sweepIndex) &&
                        (right == outside || SweepOf(right) != sweepIndex))
                    {
                        continue;
                    }
                    double original = around + Leg(routed, left, right);
                    foreach (bool flipped in new[] { false, true })
                    {
                        int head = flipped ? end : start;
                        int tail = flipped ? start : end;
                        if (closed + Leg(direct, left, head) + Leg(direct, tail, right) + tolerance >= original ||
                            closed + Leg(routed, left, head) + Leg(routed, tail, right) + tolerance >= original)
                        {
                            continue;
                        }
                        if (flipped) FlipRun(order, first, length);
                        var moved = new int[length];
                        Array.Copy(order, first, moved, 0, length);
                        if (gap > first)
                        {
                            Array.Copy(order, past, order, first, gap - past);
                            Array.Copy(moved, 0, order, gap - length, length);
                        }
                        else
                        {
                            Array.Copy(order, gap, order, gap + length, first - gap);
                            Array.Copy(moved, 0, order, gap, length);
                        }
                        return true;
                    }
                }
                return false;
            }

            bool MovePass(int[] order)
            {
                bool improved = false;
                for (int first = 0; first < count; first++)
                {
                    for (int length = 1; length <= maxMoved; length++)
                    {
                        if (!TryMove(order, first, length)) continue;
                        improved = true;
                        break;
                    }
                }
                return improved;
            }

            int[] Search(int[] order)
            {
                for (int pass = 0; pass < maxPasses && ReversePass(order, false); pass++) { }
                for (int pass = 0; freeEnds && pass < maxPasses; pass++)
                {
                    bool reversed = ReversePass(order, true);
                    bool moved = MovePass(order);
                    if (!reversed && !moved) break;
                }
                return order;
            }

            double RouteLength(int[] order)
            {
                double total = Leg(routed, ExitBefore(order, count), outside);
                for (int i = 0; i < count; i++) total += Leg(routed, ExitBefore(order, i), order[i]);
                return total;
            }

            int[] order = Search((int[])sweepOrder.Clone());
            if (freeEnds)
            {
                // Both flight directions of the sweep are tried, because neither end is given.
                int[] other = Search(Array.ConvertAll(sweepOrder, index => index ^ 1));
                if (RouteLength(other) + tolerance < RouteLength(order)) order = other;
            }

            var optimized = new List<CoverageSegment>(count);
            for (int i = 0; i < count; i++)
            {
                int idx = order[i];
                CoverageSegment orig = segments[idx >> 1];
                if ((idx & 1) != 0)
                {
                    optimized.Add(new CoverageSegment(
                        new Line2D(orig.Coverage.B, orig.Coverage.A),
                        new Line2D(orig.Flight.B, orig.Flight.A)));
                }
                else
                {
                    optimized.Add(orig);
                }
            }
            return optimized;
        }
    }

    public static class SurveyPlanner
    {
        private const double DegToRad = Math.PI / 180.0;
        private const double RadToDeg = 180.0 / Math.PI;

        private static readonly CameraPreset[] Presets =
        {
            new CameraPreset("mavic3e", "DJI Mavic 3 Enterprise (M3E)", 17.3, 13.0, 12.29, 5280, 3956),
            new CameraPreset("p4rtk", "DJI Phantom 4 RTK", 13.2, 8.8, 8.8, 5472, 3648),
            new CameraPreset("matrice30", "DJI Matrice 30 Wide", 6.4, 4.8, 4.5, 4000, 3000),
            new CameraPreset("sony_rx1r2", "Sony RX1R II (35mm FF)", 35.9, 24.0, 35.0, 7952, 5304),
            new CameraPreset("sony_a6000", "Sony A6000 (20mm APS-C)", 23.5, 15.6, 20.0, 6000, 4000),
        };

        private static readonly string[] BatteryPalette =
        {
            "#facc15", "#fb923c", "#4ade80", "#f472b6", "#a78bfa", "#34d399", "#f87171", "#60a5fa",
        };

        public static IReadOnlyList<CameraPreset> CameraPresets => Presets;

        internal static double Clamp(double v, double min, double max) =>
            v < min ? min : (v > max ? max : v);

        internal static double Hypot(double x, double y) => Math.Sqrt(x * x + y * y);
        internal static double PtDist(Point2D a, Point2D b) => Hypot(b.X - a.X, b.Y - a.Y);
        internal static double PtDot(Point2D a, Point2D b) => a.X * b.X + a.Y * b.Y;
        internal static double PtCross(Point2D a, Point2D b) => a.X * b.Y - a.Y * b.X;
        internal static double LineLen(Line2D l) => PtDist(l.A, l.B);
        internal static Point2D LinePointAt(Line2D l, double t) => new Point2D(l.A.X + (l.B.X - l.A.X) * t, l.A.Y + (l.B.Y - l.A.Y) * t);

        private static double LineAngleDeg(Line2D l)
        {
            double deg = Math.Atan2(-(l.B.Y - l.A.Y), l.B.X - l.A.X) * RadToDeg;
            if (deg < 0.0) deg += 360.0;
            return deg;
        }

        internal static double DistanceToSegment(Point2D pt, Line2D line)
        {
            Point2D d = line.B - line.A;
            double lenSq = PtDot(d, d);
            double t = lenSq > 0.0 ? Clamp(PtDot(pt - line.A, d) / lenSq, 0.0, 1.0) : 0.0;
            return PtDist(pt, LinePointAt(line, t));
        }

        internal static Point2D? SegmentIntersection(Line2D l1, Line2D l2)
        {
            Point2D r = l1.B - l1.A;
            Point2D s = l2.B - l2.A;
            double denom = PtCross(r, s);
            if (Math.Abs(denom) < 1e-12) return null;
            Point2D qp = l2.A - l1.A;
            double t = PtCross(qp, s) / denom;
            double u = PtCross(qp, r) / denom;
            const double eps = 1e-9;
            if (t >= -eps && t <= 1.0 + eps && u >= -eps && u <= 1.0 + eps)
            {
                return LinePointAt(l1, Clamp(t, 0.0, 1.0));
            }
            return null;
        }

        private static Point2D RotatePoint(Point2D pt, Point2D origin, double angleDeg)
        {
            double rad = DegToRad * -angleDeg;
            double cosR = Math.Cos(rad);
            double sinR = Math.Sin(rad);
            double dx = pt.X - origin.X;
            double dy = pt.Y - origin.Y;
            return new Point2D(dx * cosR - dy * sinR + origin.X, dx * sinR + dy * cosR + origin.Y);
        }

        private static double ClampGridAngle90(double angle)
        {
            while (angle > 90.0) angle -= 180.0;
            while (angle < -90.0) angle += 180.0;
            return angle;
        }

        private static double RoundTo(double value, int decimals)
        {
            double factor = Math.Pow(10.0, decimals);
            return Math.Round(value * factor, MidpointRounding.AwayFromZero) / factor;
        }

        private static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        private static List<Point2D> OffsetPolygonVertices(IReadOnlyList<Point2D> localPolygon, IReadOnlyList<double> totalOffsets)
        {
            int n = localPolygon.Count;
            double sign = Area2D.SignedPolygonArea(localPolygon) >= 0.0 ? 1.0 : -1.0;
            var result = new List<Point2D>(n);

            for (int i = 0; i < n; i++)
            {
                Point2D prevPt = localPolygon[(i + n - 1) % n];
                Point2D currPt = localPolygon[i];
                Point2D nextPt = localPolygon[(i + 1) % n];
                Point2D ePrev = currPt - prevPt;
                Point2D eNext = nextPt - currPt;
                double lPrev = Hypot(ePrev.X, ePrev.Y);
                double lNext = Hypot(eNext.X, eNext.Y);
                double d = i < totalOffsets.Count ? totalOffsets[i] : 0.0;

                if (Math.Abs(d) <= 1e-9 || lPrev < 1e-9 || lNext < 1e-9)
                {
                    result.Add(currPt);
                    continue;
                }
                var nPrev = new Point2D((-ePrev.Y / lPrev) * sign, (ePrev.X / lPrev) * sign);
                var nNext = new Point2D((-eNext.Y / lNext) * sign, (eNext.X / lNext) * sign);
                double bx = nPrev.X + nNext.X;
                double by = nPrev.Y + nNext.Y;
                double denom = 1.0 + (nPrev.X * nNext.X + nPrev.Y * nNext.Y);

                double mx = nPrev.X;
                double my = nPrev.Y;
                if (denom >= 1e-4)
                {
                    mx = bx / denom;
                    my = by / denom;
                    double mLen = Hypot(mx, my);
                    if (mLen > 2.5)
                    {
                        mx = (mx / mLen) * 2.5;
                        my = (my / mLen) * 2.5;
                    }
                }
                result.Add(new Point2D(currPt.X + mx * d, currPt.Y + my * d));
            }
            return result;
        }

        private static (Area2D Area, List<Point2D> AdjustedVertices, bool IsAdjusted) ComputeAdjustedSurveyArea(
            IReadOnlyList<Point2D> localPolygon, double boundaryInset, IReadOnlyList<double> vertexOffsets)
        {
            int n = localPolygon.Count;
            double inset = IsFinite(boundaryInset) ? boundaryInset : 0.0;
            var offsets = new double[n];
            bool hasPerVertex = false;
            for (int i = 0; i < n && i < vertexOffsets.Count; i++)
            {
                if (IsFinite(vertexOffsets[i]))
                {
                    offsets[i] = vertexOffsets[i];
                    if (Math.Abs(offsets[i]) > 1e-6) hasPerVertex = true;
                }
            }

            if (Math.Abs(inset) <= 1e-6 && !hasPerVertex)
            {
                return (Area2D.FromPolygon(localPolygon), new List<Point2D>(localPolygon), false);
            }

            if (!hasPerVertex)
            {
                Area2D baseArea = Area2D.FromPolygon(localPolygon);
                Area2D area = inset > 0.0 ? baseArea.Shrunk(inset, 2.5) : baseArea.Expanded(-inset, 2.0);
                double[] uniform = Enumerable.Repeat(inset, n).ToArray();
                return (area, OffsetPolygonVertices(localPolygon, uniform), true);
            }

            double[] totalOffsets = new double[n];
            for (int i = 0; i < n; i++) totalOffsets[i] = inset + offsets[i];
            List<Point2D> adjustedVertices = OffsetPolygonVertices(localPolygon, totalOffsets);
            double signedOrig = Area2D.SignedPolygonArea(localPolygon);
            double signedAdj = Area2D.SignedPolygonArea(adjustedVertices);
            if (signedOrig * signedAdj <= 0.0 || Math.Abs(signedAdj) < 1.0)
            {
                return (Area2D.Empty, adjustedVertices, true);
            }
            return (Area2D.FromOrientedRingPositive(adjustedVertices, signedOrig > 0.0), adjustedVertices, true);
        }

        private static List<Line2D> IntersectLinesWithPolygon(IReadOnlyList<Line2D> lineList, IReadOnlyList<Point2D> closedPoly)
        {
            var resultLines = new List<Line2D>();
            if (closedPoly.Count < 2) return resultLines;
            int edgeCount = closedPoly.Count - 1;
            for (int i = 0; i < lineList.Count; i++)
            {
                Line2D line = lineList[i];
                var intersections = new List<Point2D>();
                for (int j = 0; j < edgeCount; j++)
                {
                    Point2D? hit = SegmentIntersection(line, new Line2D(closedPoly[j], closedPoly[j + 1]));
                    if (hit.HasValue && !intersections.Any(p => PtDist(p, hit.Value) < 1e-7))
                    {
                        intersections.Add(hit.Value);
                    }
                }
                if (intersections.Count > 1)
                {
                    Point2D firstPt = intersections[0];
                    Point2D secondPt = intersections[1];
                    double maxDist = 0.0;
                    for (int a = 0; a < intersections.Count; a++)
                    {
                        for (int b = a + 1; b < intersections.Count; b++)
                        {
                            double d = PtDist(intersections[a], intersections[b]);
                            if (d > maxDist)
                            {
                                firstPt = intersections[a];
                                secondPt = intersections[b];
                                maxDist = d;
                            }
                        }
                    }
                    resultLines.Add(new Line2D(firstPt, secondPt));
                }
            }
            return resultLines;
        }

        private static List<Line2D> AdjustLineDirection(IReadOnlyList<Line2D> lineList)
        {
            var result = new List<Line2D>(lineList.Count);
            double firstAngle = 0.0;
            for (int i = 0; i < lineList.Count; i++)
            {
                double ang = LineAngleDeg(lineList[i]);
                if (i == 0) firstAngle = ang;
                double diff = Math.Abs(ang - firstAngle);
                if (diff > 180.0) diff = 360.0 - diff;
                result.Add(diff > 1.0 ? new Line2D(lineList[i].B, lineList[i].A) : lineList[i]);
            }
            return result;
        }

        private static void AdjustTransectsToEntry(List<List<GeoPoint>> transects, EntryLocation entryPoint)
        {
            if (transects.Count == 0) return;
            bool reversePoints = entryPoint == EntryLocation.BottomLeft || entryPoint == EntryLocation.BottomRight;
            bool reverseTransects = entryPoint == EntryLocation.TopRight || entryPoint == EntryLocation.BottomRight;
            if (reversePoints)
            {
                foreach (List<GeoPoint> t in transects) t.Reverse();
            }
            if (reverseTransects) transects.Reverse();
        }

        private static void OptimizeTransectsForShortestDistance(GeoPoint distanceCoord, List<List<GeoPoint>> transects)
        {
            if (transects.Count == 0) return;
            double[] dists =
            {
                GeoMath.Distance(transects[0][0], distanceCoord),
                GeoMath.Distance(transects[0][transects[0].Count - 1], distanceCoord),
                GeoMath.Distance(transects[transects.Count - 1][0], distanceCoord),
                GeoMath.Distance(transects[transects.Count - 1][transects[transects.Count - 1].Count - 1], distanceCoord),
            };
            int shortestIdx = 0;
            for (int k = 1; k < 4; k++)
            {
                if (dists[k] < dists[shortestIdx]) shortestIdx = k;
            }
            if (shortestIdx > 1) transects.Reverse();
            if ((shortestIdx & 1) != 0)
            {
                foreach (List<GeoPoint> t in transects) t.Reverse();
            }
        }

        private static Area2D BuildExclusionAreas(
            IReadOnlyList<Obstacle> obstacles, LocalProjection proj, double gridAngleDeg, double clearance)
        {
            var geoms = new List<Area2D>();
            double expandDist = Math.Max(0.0, clearance) + PlannerConstants.RoutingTolerance;

            foreach (Obstacle obs in obstacles)
            {
                if (obs.Inclusion) continue;
                if (obs is PolygonObstacle polyObs)
                {
                    if (polyObs.Vertices.Count < 3) continue;
                    var localPoly = polyObs.Vertices.Select(proj.ToLocal).ToList();
                    Area2D polyArea = Area2D.FromPolygon(localPoly);
                    if (!polyArea.IsEmpty) geoms.Add(polyArea.Expanded(expandDist, 2.0));
                }
                else if (obs is CircleObstacle circObs)
                {
                    if (!IsFinite(circObs.Center.Lat) || !IsFinite(circObs.Center.Lon) ||
                        !IsFinite(circObs.Radius) || circObs.Radius <= 0.0)
                    {
                        continue;
                    }
                    double expandedRadius = (circObs.Radius + expandDist) / Math.Cos(Math.PI / PlannerConstants.CircleSides);
                    double rotation = Math.PI / PlannerConstants.CircleSides - gridAngleDeg * DegToRad;
                    Point2D c = proj.ToLocal(circObs.Center);
                    var octagon = new List<Point2D>(PlannerConstants.CircleSides);
                    for (int v = 0; v < PlannerConstants.CircleSides; v++)
                    {
                        double theta = rotation + 2.0 * Math.PI * v / PlannerConstants.CircleSides;
                        octagon.Add(new Point2D(c.X + Math.Cos(theta) * expandedRadius, c.Y + Math.Sin(theta) * expandedRadius));
                    }
                    Area2D octArea = Area2D.FromPolygon(octagon);
                    if (!octArea.IsEmpty) geoms.Add(octArea);
                }
            }
            return Area2D.UnionAll(geoms);
        }

        private static List<List<TransectPoint>> BuildSinglePolygonTransects(
            IReadOnlyList<Point2D> polygonPoints,
            SurveyOptions options,
            LocalProjection proj,
            bool refly,
            IReadOnlyList<List<TransectPoint>> existingTransects,
            GeoPoint? startTargetCoord)
        {
            if (polygonPoints.Count < 3) return new List<List<TransectPoint>>();
            var closedPoly = new List<Point2D>(polygonPoints.Count + 1);
            closedPoly.AddRange(polygonPoints);
            closedPoly.Add(polygonPoints[0]);

            double minX = polygonPoints[0].X, maxX = polygonPoints[0].X;
            double minY = polygonPoints[0].Y, maxY = polygonPoints[0].Y;
            for (int i = 1; i < polygonPoints.Count; i++)
            {
                Point2D p = polygonPoints[i];
                if (p.X < minX) minX = p.X;
                if (p.X > maxX) maxX = p.X;
                if (p.Y < minY) minY = p.Y;
                if (p.Y > maxY) maxY = p.Y;
            }
            var boundingCenter = new Point2D((minX + maxX) * 0.5, (minY + maxY) * 0.5);
            double diagonal = Hypot(maxX - minX, maxY - minY);
            double maxWidth = diagonal * 1.5;
            if (maxWidth <= 0.0) return new List<List<TransectPoint>>();

            double gridAngle = ClampGridAngle90(options.GridAngle) + (refly ? 90.0 : 0.0);
            double gridSpacing = options.Spacing;
            double halfW = maxWidth * 0.5;
            var lineList = new List<Line2D>();

            if (!IsFinite(gridSpacing) || gridSpacing <= 0.0)
            {
                lineList.Add(new Line2D(
                    RotatePoint(new Point2D(boundingCenter.X, boundingCenter.Y - halfW), boundingCenter, gridAngle),
                    RotatePoint(new Point2D(boundingCenter.X, boundingCenter.Y + halfW), boundingCenter, gridAngle)));
            }
            else
            {
                gridSpacing = Math.Max(gridSpacing, diagonal / PlannerConstants.MaxTransectCount);
                double transectX = boundingCenter.X - halfW;
                double transectXMax = transectX + maxWidth;
                while (transectX < transectXMax)
                {
                    lineList.Add(new Line2D(
                        RotatePoint(new Point2D(transectX, boundingCenter.Y - halfW), boundingCenter, gridAngle),
                        RotatePoint(new Point2D(transectX, boundingCenter.Y + halfW), boundingCenter, gridAngle)));
                    transectX += gridSpacing;
                }
            }

            List<Line2D> intersectLines = IntersectLinesWithPolygon(lineList, closedPoly);
            if (intersectLines.Count < 2 && lineList.Count > 0)
            {
                Line2D firstLine = lineList[0];
                Point2D offset = boundingCenter - LinePointAt(firstLine, 0.5);
                var centerLine = new Line2D(firstLine.A + offset, firstLine.B + offset);
                intersectLines = IntersectLinesWithPolygon(new[] { centerLine }, closedPoly);
            }

            List<Line2D> resultLines = AdjustLineDirection(intersectLines);
            var transects = resultLines.Select(l => new List<GeoPoint> { proj.ToGeo(l.A), proj.ToGeo(l.B) }).ToList();

            if (!refly && startTargetCoord.HasValue)
            {
                OptimizeTransectsForShortestDistance(startTargetCoord.Value, transects);
            }
            else
            {
                AdjustTransectsToEntry(transects, options.EntryPoint);
            }

            if (refly && existingTransects.Count > 0 && existingTransects[existingTransects.Count - 1].Count > 0)
            {
                List<TransectPoint> lastExisting = existingTransects[existingTransects.Count - 1];
                OptimizeTransectsForShortestDistance(lastExisting[lastExisting.Count - 1].Coord, transects);
            }

            if (options.FlyAlternateTransects)
            {
                var alt = new List<List<GeoPoint>>(transects.Count);
                for (int i = 0; i < transects.Count; i += 2) alt.Add(transects[i]);
                for (int i = transects.Count - 1; i > 0; i--)
                {
                    if ((i & 1) == 1) alt.Add(transects[i]);
                }
                transects = alt;
            }

            bool reverseVertices = false;
            for (int i = 0; i < transects.Count; i++)
            {
                if (reverseVertices) transects[i].Reverse();
                reverseVertices = !reverseVertices;
            }

            double turnaround = Math.Max(0.0, options.TurnaroundDistance);
            double triggerDist = Math.Max(0.0, options.TriggerDistance);
            var built = new List<List<TransectPoint>>(transects.Count);

            foreach (List<GeoPoint> t in transects)
            {
                if (t.Count < 2) continue;
                GeoPoint entry = t[0];
                GeoPoint exitPt = t[1];
                var item = new List<TransectPoint>();
                if (turnaround > 0.0)
                {
                    double az = GeoMath.Azimuth(entry, exitPt);
                    item.Add(new TransectPoint(GeoMath.AtDistanceAndAzimuth(entry, -turnaround, az), CoordType.Turnaround));
                }
                item.Add(new TransectPoint(entry, CoordType.SurveyEntry));
                if (options.HoverAndCapture && triggerDist > 0.0)
                {
                    double segLen = GeoMath.Distance(entry, exitPt);
                    double az = GeoMath.Azimuth(entry, exitPt);
                    for (double d = triggerDist; d < segLen; d += triggerDist)
                    {
                        item.Add(new TransectPoint(GeoMath.AtDistanceAndAzimuth(entry, d, az), CoordType.InteriorHoverTrigger));
                    }
                }
                item.Add(new TransectPoint(exitPt, CoordType.SurveyExit));
                if (turnaround > 0.0)
                {
                    double az = GeoMath.Azimuth(exitPt, entry);
                    item.Add(new TransectPoint(GeoMath.AtDistanceAndAzimuth(exitPt, -turnaround, az), CoordType.Turnaround));
                }
                built.Add(item);
            }
            return built;
        }

        private static GeoPoint? FindCoordByType(IReadOnlyList<TransectPoint> transect, CoordType target)
        {
            for (int i = 0; i < transect.Count; i++)
            {
                if (transect[i].CoordType == target) return transect[i].Coord;
            }
            return null;
        }

        private static PlanResult PlanSurveySingle(
            IReadOnlyList<GeoPoint> rawPoly, IReadOnlyList<Obstacle> obsList, SurveyOptions opts)
        {
            if (rawPoly.Count < 3)
            {
                return new PlanResult
                {
                    Ok = false,
                    ErrorCode = "minVertices",
                    Error = "Survey polygon must contain at least 3 vertices.",
                };
            }

            GeoPoint origin = rawPoly[0];
            var proj = new LocalProjection(origin);
            List<Point2D> localRawPoly = rawPoly.Select(proj.ToLocal).ToList();
            double rawSurveyAreaSqm = Area2D.FromPolygon(localRawPoly).TotalAreaSqMeters();

            var (surveyArea, adjustedVertices, isAdjusted) =
                ComputeAdjustedSurveyArea(localRawPoly, opts.BoundaryInset, opts.VertexOffsets);

            List<List<Point2D>> outerRingsLocal = surveyArea.OuterRings();
            List<List<GeoPoint>> effectiveSurveyRings = outerRingsLocal.Select(r => r.Select(proj.ToGeo).ToList()).ToList();
            List<GeoPoint> adjustedVerticesGeo = adjustedVertices.Select(proj.ToGeo).ToList();
            int? validStartIdx = opts.StartVertexIndex.HasValue && opts.StartVertexIndex.Value >= 0 && opts.StartVertexIndex.Value < rawPoly.Count
                ? opts.StartVertexIndex
                : null;

            if (surveyArea.IsEmpty || effectiveSurveyRings.Count == 0)
            {
                return new PlanResult
                {
                    Ok = false,
                    ErrorCode = "insetCollapsed",
                    Error = "Boundary inset collapsed the survey area to zero.",
                    AdjustedVertices = adjustedVerticesGeo,
                    BoundaryAdjusted = isAdjusted,
                    StartVertexIndex = validStartIdx,
                };
            }

            IReadOnlyList<Point2D> effectiveLocalPoly = localRawPoly;
            if (isAdjusted && outerRingsLocal.Count > 0)
            {
                effectiveLocalPoly = outerRingsLocal.OrderByDescending(r => Math.Abs(Area2D.SignedPolygonArea(r))).First();
            }

            GeoPoint? startTargetCoord = validStartIdx.HasValue
                ? (isAdjusted ? adjustedVerticesGeo[validStartIdx.Value] : rawPoly[validStartIdx.Value])
                : (GeoPoint?)null;

            List<List<TransectPoint>> transects = BuildSinglePolygonTransects(
                effectiveLocalPoly, opts, proj, false, Array.Empty<List<TransectPoint>>(), startTargetCoord);
            if (opts.Refly90Degrees && transects.Count > 0)
            {
                transects.AddRange(BuildSinglePolygonTransects(effectiveLocalPoly, opts, proj, true, transects, null));
            }

            List<Obstacle> activeExclusions = obsList.Where(o => !o.Inclusion).ToList();
            double turnaround = Math.Max(0.0, opts.TurnaroundDistance);
            Area2D flightArea = surveyArea.Expanded(turnaround, 2.0);
            Area2D obstacleArea = activeExclusions.Count == 0
                ? Area2D.Empty
                : BuildExclusionAreas(activeExclusions, proj, opts.GridAngle, opts.Clearance);
            List<List<GeoPoint>> expandedObstacleRings = obstacleArea.Rings().Select(r => r.Select(proj.ToGeo).ToList()).ToList();

            bool obstacleAvoidanceActive = false;
            string obstacleError = string.Empty;
            string obstacleErrorCode = string.Empty;
            double transitionDistance = 0.0;
            double? unoptimizedDistance = null;

            if (transects.Count > 0 && !obstacleArea.IsEmpty && obstacleArea.Intersects(flightArea))
            {
                obstacleAvoidanceActive = true;
                Area2D coverageArea = surveyArea.Subtracted(obstacleArea);
                Area2D routingArea = flightArea.Subtracted(obstacleArea);
                var coveragePlanner = new SurveyPathPlanner(coverageArea);
                var routingPlanner = new SurveyPathPlanner(routingArea);

                var segments = new List<CoverageSegment>();
                foreach (List<TransectPoint> transect in transects)
                {
                    GeoPoint? entry = FindCoordByType(transect, CoordType.SurveyEntry);
                    GeoPoint? exitPt = FindCoordByType(transect, CoordType.SurveyExit);
                    if (!entry.HasValue || !exitPt.HasValue) continue;

                    foreach (Line2D coverage in coveragePlanner.Clip(new Line2D(proj.ToLocal(entry.Value), proj.ToLocal(exitPt.Value))))
                    {
                        Line2D flight = coverage;
                        if (turnaround > 0.0)
                        {
                            double covLen = LineLen(coverage);
                            if (covLen > PlannerConstants.GeometryTolerance)
                            {
                                Point2D ext = (coverage.B - coverage.A) * (turnaround / covLen);
                                List<Line2D> before = routingPlanner.Clip(new Line2D(coverage.A - ext, coverage.A));
                                if (before.Count > 0 && PtDist(before[before.Count - 1].B, coverage.A) < PlannerConstants.GeometryTolerance)
                                {
                                    flight = new Line2D(before[before.Count - 1].A, flight.B);
                                }
                                List<Line2D> after = routingPlanner.Clip(new Line2D(coverage.B, coverage.B + ext));
                                if (after.Count > 0 && PtDist(after[0].A, coverage.B) < PlannerConstants.GeometryTolerance)
                                {
                                    flight = new Line2D(flight.A, after[0].B);
                                }
                            }
                        }
                        segments.Add(new CoverageSegment(coverage, flight));
                        if (segments.Count > PlannerConstants.MaxTransectCount)
                        {
                            obstacleErrorCode = "tooManySegments";
                            obstacleError = "Obstacle clipping generated too many transect segments.";
                            transects.Clear();
                            break;
                        }
                    }
                    if (!string.IsNullOrEmpty(obstacleError)) break;
                }

                if (string.IsNullOrEmpty(obstacleError))
                {
                    // A pinned start corner keeps the start, so it switches free endpoints off.
                    bool freeEnds = opts.FreeEndpoints && !validStartIdx.HasValue;
                    if (!opts.FlyAlternateTransects && opts.OptimizeOrder && segments.Count >= (freeEnds ? 2 : 4))
                    {
                        double rawDist = 0.0;
                        Point2D? prevEnd = null;
                        bool rawValid = true;
                        foreach (CoverageSegment seg in segments)
                        {
                            if (prevEnd.HasValue)
                            {
                                List<Point2D> p = routingPlanner.ShortestPath(prevEnd.Value, seg.Flight.A);
                                if (p.Count == 0)
                                {
                                    rawValid = false;
                                    break;
                                }
                                for (int k = 1; k < p.Count; k++) rawDist += PtDist(p[k - 1], p[k]);
                            }
                            rawDist += LineLen(seg.Flight);
                            prevEnd = seg.Flight.B;
                        }
                        if (rawValid) unoptimizedDistance = rawDist;
                        Point2D? homeLocal = opts.HomePosition.HasValue ? proj.ToLocal(opts.HomePosition.Value) : (Point2D?)null;
                        segments = routingPlanner.OptimizeOrder(
                            segments,
                            freeEnds,
                            opts.RouteApproach ? homeLocal : null,
                            opts.RouteReturn ? homeLocal : null);
                    }

                    var planned = new List<List<TransectPoint>>();
                    Point2D? current = null;
                    double triggerDist = Math.Max(0.0, opts.TriggerDistance);

                    foreach (CoverageSegment seg in segments)
                    {
                        if (planned.Count > 0 && current.HasValue)
                        {
                            List<Point2D> path = routingPlanner.ShortestPath(current.Value, seg.Flight.A);
                            if (path.Count == 0)
                            {
                                obstacleErrorCode = "noSafePath";
                                obstacleError = "No safe path found around obstacles inside the survey area.";
                                transects.Clear();
                                break;
                            }
                            for (int i = 1; i + 1 < path.Count; i++)
                            {
                                planned[planned.Count - 1].Add(new TransectPoint(proj.ToGeo(path[i]), CoordType.Interior));
                            }
                        }

                        var tItem = new List<TransectPoint>();
                        if (turnaround > 0.0) tItem.Add(new TransectPoint(proj.ToGeo(seg.Flight.A), CoordType.Turnaround));
                        GeoPoint entryGeo = proj.ToGeo(seg.Coverage.A);
                        GeoPoint exitGeo = proj.ToGeo(seg.Coverage.B);
                        tItem.Add(new TransectPoint(entryGeo, CoordType.SurveyEntry));
                        if (opts.HoverAndCapture && triggerDist > 0.0)
                        {
                            double segLen = GeoMath.Distance(entryGeo, exitGeo);
                            double az = GeoMath.Azimuth(entryGeo, exitGeo);
                            for (double d = triggerDist; d < segLen; d += triggerDist)
                            {
                                tItem.Add(new TransectPoint(GeoMath.AtDistanceAndAzimuth(entryGeo, d, az), CoordType.InteriorHoverTrigger));
                            }
                        }
                        tItem.Add(new TransectPoint(exitGeo, CoordType.SurveyExit));
                        if (turnaround > 0.0) tItem.Add(new TransectPoint(proj.ToGeo(seg.Flight.B), CoordType.Turnaround));
                        planned.Add(tItem);
                        current = seg.Flight.B;
                    }

                    if (string.IsNullOrEmpty(obstacleError))
                    {
                        if (planned.Count == 0)
                        {
                            obstacleErrorCode = "noAreaLeft";
                            obstacleError = "No traversable survey area remains after applying obstacles.";
                        }
                        transects = planned;
                    }
                }
            }

            var approachPoints = new List<GeoPoint>();
            var departurePoints = new List<GeoPoint>();
            if (string.IsNullOrEmpty(obstacleError) && transects.Count > 0 && opts.HomePosition.HasValue &&
                (opts.RouteApproach || opts.RouteReturn))
            {
                GeoPoint surveyEntry = transects[0][0].Coord;
                GeoPoint surveyExit = transects[transects.Count - 1][transects[transects.Count - 1].Count - 1].Coord;
                GeoPoint home = opts.HomePosition.Value;

                Bounds2D? ob = obstacleArea.BoundingRect();
                if (ob.HasValue)
                {
                    double minX = ob.Value.MinX, minY = ob.Value.MinY, maxX = ob.Value.MaxX, maxY = ob.Value.MaxY;
                    foreach (GeoPoint coord in new[] { home, surveyEntry, surveyExit })
                    {
                        Point2D lp = proj.ToLocal(coord);
                        if (lp.X < minX) minX = lp.X;
                        if (lp.X > maxX) maxX = lp.X;
                        if (lp.Y < minY) minY = lp.Y;
                        if (lp.Y > maxY) maxY = lp.Y;
                    }
                    double margin = Math.Max(0.0, opts.Clearance) + PlannerConstants.RoutingTolerance;
                    Area2D transArea = Area2D.FromRect(minX - margin, minY - margin, maxX + margin, maxY + margin).Subtracted(obstacleArea);
                    var transPlanner = new SurveyPathPlanner(transArea);

                    List<Point2D> approach = opts.RouteApproach
                        ? transPlanner.ShortestPath(proj.ToLocal(home), proj.ToLocal(surveyEntry))
                        : new List<Point2D>();
                    List<Point2D> departure = opts.RouteReturn
                        ? transPlanner.ShortestPath(proj.ToLocal(surveyExit), proj.ToLocal(home))
                        : new List<Point2D>();

                    if ((opts.RouteApproach && approach.Count == 0) || (opts.RouteReturn && departure.Count == 0))
                    {
                        obstacleErrorCode = "noTransitionPath";
                        obstacleError = "No safe approach or return path around obstacles from Home.";
                        transects.Clear();
                    }
                    else
                    {
                        if (approach.Count > 2)
                        {
                            obstacleAvoidanceActive = true;
                            for (int i = approach.Count - 2; i >= 1; i--)
                            {
                                GeoPoint coord = proj.ToGeo(approach[i]);
                                transitionDistance += GeoMath.Distance(coord, transects[0][0].Coord);
                                transects[0].Insert(0, new TransectPoint(coord, CoordType.Interior));
                            }
                        }
                        if (approach.Count >= 2) approachPoints = approach.Select(proj.ToGeo).ToList();
                        if (departure.Count > 2)
                        {
                            obstacleAvoidanceActive = true;
                            for (int i = 1; i < departure.Count; i++)
                            {
                                GeoPoint coord = proj.ToGeo(departure[i]);
                                List<TransectPoint> lastT = transects[transects.Count - 1];
                                transitionDistance += GeoMath.Distance(coord, lastT[lastT.Count - 1].Coord);
                                lastT.Add(new TransectPoint(coord, CoordType.Interior));
                            }
                        }
                        if (departure.Count >= 2) departurePoints = departure.Select(proj.ToGeo).ToList();
                    }
                }
                else
                {
                    if (opts.RouteApproach) approachPoints = new List<GeoPoint> { home, surveyEntry };
                    if (opts.RouteReturn) departurePoints = new List<GeoPoint> { surveyExit, home };
                }
            }

            if (!string.IsNullOrEmpty(obstacleError))
            {
                return new PlanResult
                {
                    Ok = false,
                    Error = obstacleError,
                    ErrorCode = obstacleErrorCode,
                    ObstacleAvoidanceActive = obstacleAvoidanceActive,
                    ExpandedObstacleRings = expandedObstacleRings,
                    EffectiveSurveyRings = effectiveSurveyRings,
                    AdjustedVertices = adjustedVerticesGeo,
                    BoundaryAdjusted = isAdjusted,
                    StartVertexIndex = validStartIdx,
                };
            }

            var waypoints = new List<PlannedWaypoint>();
            var coverageSegments = new List<(GeoPoint, GeoPoint)>();
            var transitSegments = new List<(GeoPoint, GeoPoint)>();
            double totalDistance = 0.0, coverageDistance = 0.0, transitDistance = 0.0;
            int captureStops = 0, seq = 1;

            for (int tIdx = 0; tIdx < transects.Count; tIdx++)
            {
                bool inCoverage = false;
                foreach (TransectPoint tp in transects[tIdx])
                {
                    if (waypoints.Count > 0)
                    {
                        PlannedWaypoint prev = waypoints[waypoints.Count - 1];
                        double segDist = GeoMath.Distance(prev.Coord, tp.Coord);
                        if (segDist < 1e-4 && prev.CoordType == tp.CoordType) continue;
                        totalDistance += segDist;
                        if (inCoverage && (tp.CoordType == CoordType.SurveyExit || tp.CoordType == CoordType.InteriorHoverTrigger))
                        {
                            coverageDistance += segDist;
                            coverageSegments.Add((prev.Coord, tp.Coord));
                        }
                        else
                        {
                            transitDistance += segDist;
                            transitSegments.Add((prev.Coord, tp.Coord));
                        }
                    }

                    if (tp.CoordType == CoordType.SurveyEntry)
                    {
                        inCoverage = true;
                        captureStops++;
                    }
                    else if (tp.CoordType == CoordType.InteriorHoverTrigger)
                    {
                        captureStops++;
                    }
                    else if (tp.CoordType == CoordType.SurveyExit)
                    {
                        inCoverage = false;
                        captureStops++;
                    }

                    waypoints.Add(new PlannedWaypoint(seq++, tp.Coord, tp.CoordType, tIdx, opts.Altitude));
                }
            }

            double triggerDistFinal = Math.Max(0.0, opts.TriggerDistance);
            int cameraShots = 0;
            if (triggerDistFinal > 0.0)
            {
                if (opts.HoverAndCapture)
                {
                    cameraShots = captureStops;
                }
                else
                {
                    foreach (List<TransectPoint> t in transects)
                    {
                        GeoPoint? entry = FindCoordByType(t, CoordType.SurveyEntry);
                        GeoPoint? exitPt = FindCoordByType(t, CoordType.SurveyExit);
                        if (entry.HasValue && exitPt.HasValue)
                        {
                            cameraShots += (int)Math.Ceiling(GeoMath.Distance(entry.Value, exitPt.Value) / triggerDistFinal);
                        }
                    }
                }
            }

            double homeApproachExtra = 0.0, homeReturnExtra = 0.0;
            if (opts.HomePosition.HasValue && waypoints.Count > 0)
            {
                GeoPoint homePt = opts.HomePosition.Value;
                if (opts.RouteApproach)
                {
                    double dStart = GeoMath.Distance(homePt, waypoints[0].Coord);
                    if (dStart > 0.05) homeApproachExtra = dStart;
                }
                if (opts.RouteReturn)
                {
                    double dEnd = GeoMath.Distance(waypoints[waypoints.Count - 1].Coord, homePt);
                    if (dEnd > 0.05) homeReturnExtra = dEnd;
                }
            }
            double homeTransitionExtra = homeApproachExtra + homeReturnExtra;
            totalDistance += homeTransitionExtra;
            transitDistance += homeTransitionExtra;
            transitionDistance += homeTransitionExtra;

            double hoverDelaySeconds = opts.HoverAndCapture ? captureStops : 0.0;
            double speed = Math.Max(0.5, opts.Speed > 0.0 ? opts.Speed : 5.0);
            double estimatedTimeSeconds = totalDistance / speed + hoverDelaySeconds;
            double surveyAreaSqm = surveyArea.TotalAreaSqMeters();
            double effectiveAreaSqm = obstacleArea.IsEmpty ? surveyAreaSqm : surveyArea.Subtracted(obstacleArea).TotalAreaSqMeters();

            double savedBy2Opt = unoptimizedDistance.HasValue && unoptimizedDistance.Value > (totalDistance - transitionDistance) + 0.1
                ? unoptimizedDistance.Value - (totalDistance - transitionDistance)
                : 0.0;
            double savedPct = unoptimizedDistance.HasValue && unoptimizedDistance.Value > 0.0 && savedBy2Opt > 0.0
                ? (savedBy2Opt / unoptimizedDistance.Value) * 100.0
                : 0.0;

            return new PlanResult
            {
                Ok = true,
                ObstacleAvoidanceActive = obstacleAvoidanceActive,
                Transects = transects,
                Waypoints = waypoints,
                CoverageSegments = coverageSegments,
                TransitSegments = transitSegments,
                ApproachPoints = approachPoints,
                DeparturePoints = departurePoints,
                ExpandedObstacleRings = expandedObstacleRings,
                EffectiveSurveyRings = effectiveSurveyRings,
                AdjustedVertices = adjustedVerticesGeo,
                BoundaryAdjusted = isAdjusted,
                StartVertexIndex = validStartIdx,
                Stats = new PlanStats
                {
                    TransectCount = transects.Count,
                    WaypointCount = waypoints.Count,
                    TotalDistance = totalDistance,
                    CoverageDistance = coverageDistance,
                    TransitDistance = transitDistance,
                    TransitionDistance = transitionDistance,
                    RawSurveyAreaSqm = rawSurveyAreaSqm,
                    SurveyAreaSqm = surveyAreaSqm,
                    EffectiveAreaSqm = effectiveAreaSqm,
                    CameraShots = cameraShots,
                    HoverDelaySeconds = hoverDelaySeconds,
                    EstimatedTimeSeconds = estimatedTimeSeconds,
                    UnoptimizedDistance = unoptimizedDistance,
                    SavedBy2Opt = savedBy2Opt,
                    SavedBy2OptPercent = savedPct,
                },
            };
        }

        private static int NormalizeOptimalAngle(double angle)
        {
            int a = (int)Math.Round(angle, MidpointRounding.AwayFromZero);
            while (a > 90) a -= 180;
            while (a <= -90) a += 180;
            return a == 0 ? 0 : a;
        }

        private static double CircularAngleDiffDeg(double a, double b)
        {
            int d = Math.Abs(NormalizeOptimalAngle(a) - NormalizeOptimalAngle(b));
            return d > 90 ? 180 - d : d;
        }

        private static List<int> CollectGeometryEdgeAngles(IReadOnlyList<GeoPoint> surveyPolygon, IReadOnlyList<Obstacle> obstacles)
        {
            var angles = new List<int>();
            if (surveyPolygon.Count < 3) return angles;
            var proj = new LocalProjection(surveyPolygon[0]);

            void AddRing(IReadOnlyList<GeoPoint> ring)
            {
                if (ring.Count < 2) return;
                List<Point2D> local = ring.Select(proj.ToLocal).ToList();
                int n = local.Count;
                for (int i = 0; i < n; i++)
                {
                    Point2D p1 = local[i];
                    Point2D p2 = local[(i + 1) % n];
                    double dx = p2.X - p1.X;
                    double dy = p2.Y - p1.Y;
                    if (Hypot(dx, dy) > 1e-3)
                    {
                        int parallel = NormalizeOptimalAngle(Math.Atan2(dx, dy) * RadToDeg);
                        int perp = NormalizeOptimalAngle(parallel + 90);
                        angles.Add(parallel);
                        angles.Add(perp);
                    }
                }
            }

            AddRing(surveyPolygon);
            foreach (Obstacle obs in obstacles)
            {
                if (!obs.Inclusion && obs is PolygonObstacle p && p.Vertices.Count >= 3) AddRing(p.Vertices);
            }
            return angles;
        }

        private sealed class CandidateRecord
        {
            public int Angle;
            public EntryLocation Entry;
            public SurveyOptions Opts = new SurveyOptions();
            public PlanResult Result = new PlanResult();
        }

        private static (long Total, long Transit, int WpCount, int AbsAngle) CandidateSortKey(CandidateRecord rec)
        {
            PlanStats s = rec.Result.Stats!;
            return (
                (long)Math.Round(s.TotalDistance * 10000.0, MidpointRounding.AwayFromZero),
                (long)Math.Round(s.TransitDistance * 10000.0, MidpointRounding.AwayFromZero),
                s.WaypointCount,
                Math.Abs(rec.Angle)
            );
        }

        private static double ComputeMinCoverageThreshold(
            IReadOnlyList<CandidateRecord> candidates, SurveyOptions opts, double minCoverageRatio)
        {
            if (candidates.Count == 0) return 0.0;
            double ratio = Clamp(minCoverageRatio, 0.0, 1.0);
            if (ratio <= 0.0) return 0.0;
            double peakCov = candidates.Max(r => r.Result.Stats?.CoverageDistance ?? 0.0);
            if (peakCov <= 0.0) return 0.0;
            double effArea = candidates[0].Result.Stats?.EffectiveAreaSqm ?? 0.0;
            double spacing = Math.Max(1e-3, opts.Spacing > 0.0 ? opts.Spacing : 20.0);
            double reflyFactor = opts.Refly90Degrees ? 2.0 : 1.0;
            double expectedCov = effArea > 0.0 ? (effArea / spacing) * reflyFactor : peakCov;
            double refCov = Math.Min(peakCov, expectedCov > 0.0 ? expectedCov : peakCov);
            return refCov * ratio - 1e-6;
        }

        private static List<CandidateRecord> SelectCoverageQualified(
            IReadOnlyList<CandidateRecord> candidates, SurveyOptions opts, double minCoverageRatio)
        {
            if (candidates.Count == 0) return new List<CandidateRecord>();
            double minCov = ComputeMinCoverageThreshold(candidates, opts, minCoverageRatio);
            if (minCov <= 0.0) return candidates.ToList();
            List<CandidateRecord> qualified = candidates.Where(r => (r.Result.Stats?.CoverageDistance ?? 0.0) >= minCov).ToList();
            return qualified.Count > 0 ? qualified : candidates.ToList();
        }

        public static PlanResult PlanSurvey(
            IReadOnlyList<GeoPoint> surveyPolygon,
            IReadOnlyList<Obstacle>? obstacles = null,
            SurveyOptions? options = null)
        {
            IReadOnlyList<Obstacle> obs = obstacles ?? Array.Empty<Obstacle>();
            SurveyOptions opts = options ?? new SurveyOptions();
            if (opts.AutoOptimize)
            {
                return OptimizeSurvey(surveyPolygon, obs, opts, new OptimizeOptions { MinCoverageRatio = opts.MinCoverageRatio }).Result;
            }
            return PlanSurveySingle(surveyPolygon, obs, opts);
        }

        public static PlanResult PlanSurvey(MissionInput mission) =>
            PlanSurvey(mission.SurveyPolygon, mission.Obstacles, mission.Options);

        public static OptimizationResult OptimizeSurvey(
            IReadOnlyList<GeoPoint> surveyPolygon,
            IReadOnlyList<Obstacle>? obstacles = null,
            SurveyOptions? options = null,
            OptimizeOptions? optOptions = null)
        {
            IReadOnlyList<Obstacle> obs = obstacles ?? Array.Empty<Obstacle>();
            SurveyOptions opts = options ?? new SurveyOptions();
            OptimizeOptions optOpts = optOptions ?? new OptimizeOptions();

            int cStep = Math.Max(1, optOpts.CoarseStep);
            int fRad = Math.Max(0, optOpts.FineRadius);
            int fStep = Math.Max(1, optOpts.FineStep);
            double minCovRatio = optOpts.MinCoverageRatio;

            SurveyOptions baseSingleOpts = opts.Clone();
            baseSingleOpts.AutoOptimize = false;

            SurveyOptions effectiveOpts = baseSingleOpts.Clone();
            if (optOpts.ClearStartVertex) effectiveOpts.StartVertexIndex = null;
            effectiveOpts.OptimizeOrder = true;

            PlanResult baseline = PlanSurveySingle(surveyPolygon, obs, baseSingleOpts);
            double? baselineDist = baseline.Ok && baseline.Stats != null && baseline.Stats.TransectCount > 0
                ? baseline.Stats.TotalDistance
                : (double?)null;
            EntryLocation defaultEntry = (EntryLocation)(((int)effectiveOpts.EntryPoint % 4 + 4) % 4);

            if (surveyPolygon.Count < 3)
            {
                return new OptimizationResult
                {
                    Ok = false,
                    Result = baseline,
                    BestAngle = NormalizeOptimalAngle(opts.GridAngle),
                    BestEntryPoint = defaultEntry,
                    BestOptions = effectiveOpts,
                    EvaluatedCandidates = 1,
                };
            }

            var evalCache = new Dictionary<(int Angle, int Entry), CandidateRecord>();
            var validCandidates = new List<CandidateRecord>();

            void Evaluate(double angleDeg, int entryInt)
            {
                int normAngle = NormalizeOptimalAngle(angleDeg);
                int normEntryInt = ((entryInt % 4) + 4) % 4;
                var key = (normAngle, normEntryInt);
                if (evalCache.ContainsKey(key)) return;

                SurveyOptions candOpts = effectiveOpts.Clone();
                candOpts.GridAngle = normAngle;
                candOpts.EntryPoint = (EntryLocation)normEntryInt;
                candOpts.AutoOptimize = false;
                PlanResult res = PlanSurveySingle(surveyPolygon, obs, candOpts);
                var rec = new CandidateRecord
                {
                    Angle = normAngle,
                    Entry = (EntryLocation)normEntryInt,
                    Opts = candOpts,
                    Result = res,
                };
                evalCache[key] = rec;
                if (res.Ok && res.Stats != null && res.Stats.TransectCount > 0 && res.Stats.CoverageDistance > 0.0)
                {
                    validCandidates.Add(rec);
                }
            }

            var coarseSet = new SortedSet<int> { NormalizeOptimalAngle(opts.GridAngle), 0, 90 };
            for (int a = -90 + cStep; a <= 90; a += cStep) coarseSet.Add(NormalizeOptimalAngle(a));
            foreach (int edgeAng in CollectGeometryEdgeAngles(surveyPolygon, obs)) coarseSet.Add(edgeAng);
            foreach (int ang in coarseSet) Evaluate(ang, (int)defaultEntry);

            if (validCandidates.Count > 0 && fRad > 0)
            {
                List<CandidateRecord> sortedCoarse = SelectCoverageQualified(validCandidates, effectiveOpts, minCovRatio)
                    .OrderBy(CandidateSortKey).ToList();
                var centers = new List<int> { sortedCoarse[0].Angle };
                for (int i = 1; i < sortedCoarse.Count && centers.Count < 2; i++)
                {
                    if (CircularAngleDiffDeg(sortedCoarse[i].Angle, centers[0]) >= 5.0) centers.Add(sortedCoarse[i].Angle);
                }
                for (int idx = 0; idx < centers.Count; idx++)
                {
                    int rad = idx == 0 ? fRad : Math.Min(4, fRad);
                    for (int d = -rad; d <= rad; d += fStep) Evaluate(centers[idx] + d, (int)defaultEntry);
                }
            }

            bool hasValidStart = effectiveOpts.StartVertexIndex.HasValue &&
                                 effectiveOpts.StartVertexIndex.Value >= 0 &&
                                 effectiveOpts.StartVertexIndex.Value < surveyPolygon.Count;
            bool homeControlsEntry = effectiveOpts.HomePosition.HasValue && effectiveOpts.RouteApproach;

            if (optOpts.OptimizeEntry && !hasValidStart && !homeControlsEntry && validCandidates.Count > 0)
            {
                List<CandidateRecord> sortedRefined = SelectCoverageQualified(validCandidates, effectiveOpts, minCovRatio)
                    .OrderBy(CandidateSortKey).ToList();
                var topAngles = new List<int>();
                foreach (CandidateRecord rec in sortedRefined)
                {
                    if (!topAngles.Contains(rec.Angle))
                    {
                        topAngles.Add(rec.Angle);
                        if (topAngles.Count >= 2) break;
                    }
                }
                foreach (int ang in topAngles)
                {
                    for (int entry = 0; entry < 4; entry++) Evaluate(ang, entry);
                }
            }

            if (validCandidates.Count == 0)
            {
                return new OptimizationResult
                {
                    Ok = false,
                    Result = baseline,
                    BestAngle = NormalizeOptimalAngle(opts.GridAngle),
                    BestEntryPoint = defaultEntry,
                    BestOptions = effectiveOpts,
                    BaselineDistance = baselineDist,
                    EvaluatedCandidates = evalCache.Count,
                };
            }

            double finalMinCov = ComputeMinCoverageThreshold(validCandidates, effectiveOpts, minCovRatio);
            CandidateRecord best = SelectCoverageQualified(validCandidates, effectiveOpts, minCovRatio)
                .OrderBy(CandidateSortKey).First();

            int bestAngle = best.Angle;
            EntryLocation bestEntry = best.Entry;
            SurveyOptions bestOpts = best.Opts.Clone();
            PlanResult bestRes = best.Result;

            bool baselineQualifies = baseline.Ok && baseline.Stats != null && !optOpts.ClearStartVertex &&
                                     baseline.Stats.CoverageDistance >= finalMinCov;
            if (baselineQualifies && bestRes.Stats != null &&
                baseline.Stats!.TotalDistance + 1e-4 < bestRes.Stats.TotalDistance)
            {
                bestAngle = NormalizeOptimalAngle(opts.GridAngle);
                bestEntry = defaultEntry;
                bestOpts = baseSingleOpts.Clone();
                bestOpts.GridAngle = bestAngle;
                bestRes = baseline;
            }

            double bestDist = bestRes.Stats?.TotalDistance ?? 0.0;
            double improvementMeters = baselineDist.HasValue && baselineDist.Value > bestDist + 0.05
                ? baselineDist.Value - bestDist
                : 0.0;
            double improvementPct = baselineDist.HasValue && baselineDist.Value > 0.0 && improvementMeters > 0.0
                ? (improvementMeters / baselineDist.Value) * 100.0
                : 0.0;

            bestRes.AutoOptimized = true;
            bestRes.OptimalAngle = bestAngle;
            bestRes.EvaluatedCandidates = evalCache.Count;
            bestOpts.AutoOptimize = true;

            return new OptimizationResult
            {
                Ok = true,
                Result = bestRes,
                BestAngle = bestAngle,
                BestEntryPoint = bestEntry,
                BestOptions = bestOpts,
                BaselineDistance = baselineDist,
                ImprovementMeters = improvementMeters,
                ImprovementPercent = improvementPct,
                EvaluatedCandidates = evalCache.Count,
            };
        }

        public static OptimizationResult OptimizeSurvey(MissionInput mission, OptimizeOptions? optOptions = null) =>
            OptimizeSurvey(mission.SurveyPolygon, mission.Obstacles, mission.Options, optOptions);

        public static CameraFootprint ComputeCameraFootprint(CameraFootprintOptions? options = null)
        {
            CameraFootprintOptions opts = options ?? new CameraFootprintOptions();
            CameraPreset basePreset = Presets.FirstOrDefault(p => p.Id == opts.Preset) ?? Presets[0];

            double alt = Math.Max(1.0, opts.Altitude);
            double sw = Math.Max(0.1, opts.SensorWidthMm ?? basePreset.SensorWidthMm);
            double sh = Math.Max(0.1, opts.SensorHeightMm ?? basePreset.SensorHeightMm);
            double fl = Math.Max(0.1, opts.FocalLengthMm ?? basePreset.FocalLengthMm);
            int iw = Math.Max(1, opts.ImageWidthPx ?? basePreset.ImageWidthPx);
            int ih = Math.Max(1, opts.ImageHeightPx ?? basePreset.ImageHeightPx);
            double fOv = Clamp(opts.FrontOverlap, 0.0, 95.0);
            double sOv = Clamp(opts.SideOverlap, 0.0, 95.0);

            double acrossSensor = opts.Landscape ? sw : sh;
            double alongSensor = opts.Landscape ? sh : sw;
            double footprintW = (alt * acrossSensor) / fl;
            double footprintH = (alt * alongSensor) / fl;
            double gsdCm = ((alt * sw) / (fl * iw)) * 100.0;
            double spacingM = Math.Max(1.0, footprintW * (1.0 - sOv / 100.0));
            double triggerM = Math.Max(1.0, footprintH * (1.0 - fOv / 100.0));

            return new CameraFootprint
            {
                Preset = string.IsNullOrEmpty(opts.Preset) ? basePreset.Id : opts.Preset,
                Altitude = alt,
                SensorWidthMm = sw,
                SensorHeightMm = sh,
                FocalLengthMm = fl,
                ImageWidthPx = iw,
                ImageHeightPx = ih,
                FrontOverlap = fOv,
                SideOverlap = sOv,
                Landscape = opts.Landscape,
                FootprintWidthM = RoundTo(footprintW, 2),
                FootprintHeightM = RoundTo(footprintH, 2),
                GsdCmPerPx = RoundTo(gsdCm, 2),
                Spacing = RoundTo(spacingM, 1),
                TriggerDistance = RoundTo(triggerM, 1),
            };
        }

        private static double PolylineGeoDist(IReadOnlyList<GeoPoint> coords)
        {
            double total = 0.0;
            for (int i = 1; i < coords.Count; i++) total += GeoMath.Distance(coords[i - 1], coords[i]);
            return total;
        }

        private sealed class SwapContext
        {
            public LocalProjection Proj;
            public SurveyPathPlanner Planner;

            public SwapContext(LocalProjection proj, SurveyPathPlanner planner)
            {
                Proj = proj;
                Planner = planner;
            }
        }

        private static SwapContext? BuildSwapObstaclePlanner(
            IReadOnlyList<GeoPoint> surveyPolygon,
            IReadOnlyList<Obstacle> obstacles,
            GeoPoint homeCoord,
            IReadOnlyList<GeoPoint> extraCoords,
            double clearance)
        {
            List<Obstacle> validObs = obstacles.Where(o => !o.Inclusion).ToList();
            if (validObs.Count == 0 || surveyPolygon.Count < 3) return null;

            var proj = new LocalProjection(surveyPolygon[0]);
            double margin = Math.Max(0.0, clearance) + PlannerConstants.RoutingTolerance;
            var expanded = new List<Area2D>();

            foreach (Obstacle obs in validObs)
            {
                if (obs is PolygonObstacle p && p.Vertices.Count >= 3)
                {
                    Area2D poly = Area2D.FromPolygon(p.Vertices.Select(proj.ToLocal).ToList());
                    if (!poly.IsEmpty) expanded.Add(poly.Expanded(margin, 10.0));
                }
                else if (obs is CircleObstacle c && c.Radius > 0.0)
                {
                    Point2D cLoc = proj.ToLocal(c.Center);
                    double r = c.Radius + margin;
                    double step = 2.0 * Math.PI / PlannerConstants.CircleSides;
                    double outerR = r / Math.Cos(step * 0.5);
                    var octPts = new List<Point2D>(PlannerConstants.CircleSides);
                    for (int i = 0; i < PlannerConstants.CircleSides; i++)
                    {
                        double ang = (i + 0.5) * step;
                        octPts.Add(new Point2D(cLoc.X + outerR * Math.Cos(ang), cLoc.Y + outerR * Math.Sin(ang)));
                    }
                    Area2D poly = Area2D.FromPolygon(octPts);
                    if (!poly.IsEmpty) expanded.Add(poly);
                }
            }

            Area2D obstacleArea = Area2D.UnionAll(expanded);
            Bounds2D? ob = obstacleArea.BoundingRect();
            if (!ob.HasValue) return null;

            double minX = ob.Value.MinX, minY = ob.Value.MinY, maxX = ob.Value.MaxX, maxY = ob.Value.MaxY;
            void Grow(GeoPoint g)
            {
                Point2D lp = proj.ToLocal(g);
                if (lp.X < minX) minX = lp.X;
                if (lp.X > maxX) maxX = lp.X;
                if (lp.Y < minY) minY = lp.Y;
                if (lp.Y > maxY) maxY = lp.Y;
            }
            foreach (GeoPoint g in surveyPolygon) Grow(g);
            foreach (GeoPoint g in extraCoords) Grow(g);
            Grow(homeCoord);

            double pad = margin + 10.0;
            Area2D freeArea = Area2D.FromRect(minX - pad, minY - pad, maxX + pad, maxY + pad).Subtracted(obstacleArea);
            return freeArea.IsEmpty ? null : new SwapContext(proj, new SurveyPathPlanner(freeArea));
        }

        private static List<GeoPoint> RouteBetweenCoords(SwapContext? swapCtx, GeoPoint fromCoord, GeoPoint toCoord)
        {
            if (GeoMath.Distance(fromCoord, toCoord) < 0.25) return new List<GeoPoint> { fromCoord, toCoord };
            if (swapCtx != null)
            {
                List<Point2D> path = swapCtx.Planner.ShortestPath(swapCtx.Proj.ToLocal(fromCoord), swapCtx.Proj.ToLocal(toCoord));
                if (path.Count >= 2) return path.Select(swapCtx.Proj.ToGeo).ToList();
            }
            return new List<GeoPoint> { fromCoord, toCoord };
        }

        private sealed class TransectUnit
        {
            public List<TransectPoint> Core = new List<TransectPoint>();
            public List<TransectPoint> Trailing = new List<TransectPoint>();
            public GeoPoint Entry;
            public GeoPoint Exit;
            public double CoreDist;
            public int CoreHover;
        }

        public static BatterySplitResult SplitMissionByBattery(
            PlanResult result,
            IReadOnlyList<GeoPoint>? surveyPolygon = null,
            IReadOnlyList<Obstacle>? obstacles = null,
            SurveyOptions? options = null,
            double maxFlightTimeSec = 900.0,
            double reservePercent = 20.0)
        {
            double maxSec = Math.Max(60.0, maxFlightTimeSec);
            double resPct = Clamp(reservePercent, 0.0, 60.0);
            double usableSec = maxSec * (1.0 - resPct / 100.0);

            var outResult = new BatterySplitResult
            {
                MaxFlightTimeSec = maxSec,
                ReservePercent = resPct,
                UsableTimeSec = usableSec,
            };
            if (!result.Ok || result.Transects.Count == 0 || result.Waypoints.Count == 0) return outResult;

            SurveyOptions opts = options ?? new SurveyOptions();
            double speed = Math.Max(0.5, opts.Speed);
            double altitude = Math.Max(1.0, opts.Altitude);
            double triggerDist = Math.Max(0.0, opts.TriggerDistance);
            bool hoverMode = opts.HoverAndCapture;
            GeoPoint home = opts.HomePosition ?? result.Waypoints[0].Coord;
            bool useHomeLegs = opts.HomePosition.HasValue;

            SwapContext? swapCtx = BuildSwapObstaclePlanner(
                surveyPolygon ?? Array.Empty<GeoPoint>(),
                obstacles ?? Array.Empty<Obstacle>(),
                home,
                result.Waypoints.Select(w => w.Coord).ToList(),
                opts.Clearance);

            List<List<TransectPoint>> rawTransects = result.Transects.Select(t => new List<TransectPoint>(t)).ToList();
            int intermediate = Math.Max(0, result.ApproachPoints.Count - 2);
            rawTransects[0].RemoveRange(0, Math.Min(intermediate, rawTransects[0].Count));

            var units = new List<TransectUnit>(rawTransects.Count);
            foreach (List<TransectPoint> tr in rawTransects)
            {
                if (tr.Count == 0) continue;
                int lastCore = tr.Count - 1;
                for (int i = tr.Count - 1; i >= 0; i--)
                {
                    if (tr[i].CoordType != CoordType.Interior)
                    {
                        lastCore = i;
                        break;
                    }
                }
                var u = new TransectUnit
                {
                    Core = tr.GetRange(0, lastCore + 1),
                    Trailing = tr.GetRange(lastCore + 1, tr.Count - (lastCore + 1)),
                };
                u.Entry = u.Core[0].Coord;
                u.Exit = u.Core[u.Core.Count - 1].Coord;
                for (int i = 0; i < u.Core.Count; i++)
                {
                    if (u.Core[i].CoordType == CoordType.InteriorHoverTrigger) u.CoreHover++;
                    if (i > 0) u.CoreDist += GeoMath.Distance(u.Core[i - 1].Coord, u.Core[i].Coord);
                }
                units.Add(u);
            }

            var groups = new List<(List<TransectUnit> Units, List<GeoPoint> Approach, List<GeoPoint> Ret)>();
            var curGroup = new List<TransectUnit>();
            double curDist = 0.0;
            int curHover = 0;
            var curApproach = new List<GeoPoint>();

            foreach (TransectUnit unit in units)
            {
                if (curGroup.Count == 0)
                {
                    curApproach = RouteBetweenCoords(swapCtx, home, unit.Entry);
                    curDist = (useHomeLegs ? PolylineGeoDist(curApproach) : 0.0) + unit.CoreDist;
                    curHover = unit.CoreHover;
                    curGroup.Add(unit);
                    continue;
                }

                TransectUnit prevUnit = curGroup[curGroup.Count - 1];
                var linkCoords = new List<GeoPoint> { prevUnit.Exit };
                linkCoords.AddRange(prevUnit.Trailing.Select(tp => tp.Coord));
                linkCoords.Add(unit.Entry);
                double linkDist = PolylineGeoDist(linkCoords);
                List<GeoPoint> retPath = RouteBetweenCoords(swapCtx, unit.Exit, home);
                double retDist = useHomeLegs ? PolylineGeoDist(retPath) : 0.0;

                double projectedDist = curDist + linkDist + unit.CoreDist + retDist;
                double projectedTime = projectedDist / speed + curHover + unit.CoreHover +
                    (hoverMode ? 2.0 * (curGroup.Count + 1) : 0.0);

                if (projectedTime > usableSec)
                {
                    groups.Add((curGroup, curApproach, RouteBetweenCoords(swapCtx, prevUnit.Exit, home)));
                    curGroup = new List<TransectUnit> { unit };
                    curApproach = RouteBetweenCoords(swapCtx, home, unit.Entry);
                    curDist = (useHomeLegs ? PolylineGeoDist(curApproach) : 0.0) + unit.CoreDist;
                    curHover = unit.CoreHover;
                }
                else
                {
                    curDist += linkDist + unit.CoreDist;
                    curHover += unit.CoreHover;
                    curGroup.Add(unit);
                }
            }

            if (curGroup.Count > 0)
            {
                groups.Add((curGroup, curApproach, RouteBetweenCoords(swapCtx, curGroup[curGroup.Count - 1].Exit, home)));
            }

            int totalBatteries = groups.Count;
            for (int gIdx = 0; gIdx < totalBatteries; gIdx++)
            {
                var grp = groups[gIdx];
                List<GeoPoint> approachPts = (useHomeLegs || gIdx > 0) && grp.Approach.Count > 2
                    ? grp.Approach.GetRange(1, grp.Approach.Count - 2)
                    : new List<GeoPoint>();
                List<GeoPoint> departurePts = (useHomeLegs || gIdx + 1 < totalBatteries) && grp.Ret.Count > 2
                    ? grp.Ret.GetRange(1, grp.Ret.Count - 2)
                    : new List<GeoPoint>();

                var transects = new List<List<TransectPoint>>(grp.Units.Count);
                for (int uIdx = 0; uIdx < grp.Units.Count; uIdx++)
                {
                    TransectUnit u = grp.Units[uIdx];
                    var tr = new List<TransectPoint>();
                    if (uIdx == 0 && approachPts.Count > 0)
                    {
                        tr.AddRange(approachPts.Select(p => new TransectPoint(p, CoordType.Interior)));
                    }
                    tr.AddRange(u.Core);
                    if (uIdx + 1 < grp.Units.Count && u.Trailing.Count > 0) tr.AddRange(u.Trailing);
                    if (uIdx + 1 == grp.Units.Count && departurePts.Count > 0)
                    {
                        tr.AddRange(departurePts.Select(p => new TransectPoint(p, CoordType.Interior)));
                    }
                    transects.Add(tr);
                }

                var waypoints = new List<PlannedWaypoint>();
                var covSegs = new List<(GeoPoint, GeoPoint)>();
                var transSegs = new List<(GeoPoint, GeoPoint)>();
                int seq = 1, hoverShots = 0;
                double totalDist = 0.0, covDist = 0.0, transitDist = 0.0;
                bool inCov = false;

                for (int ti = 0; ti < transects.Count; ti++)
                {
                    foreach (TransectPoint tp in transects[ti])
                    {
                        var wp = new PlannedWaypoint(seq++, tp.Coord, tp.CoordType, ti, altitude);
                        if (tp.CoordType == CoordType.InteriorHoverTrigger) hoverShots++;
                        if (waypoints.Count > 0)
                        {
                            PlannedWaypoint prevWp = waypoints[waypoints.Count - 1];
                            double d = GeoMath.Distance(prevWp.Coord, wp.Coord);
                            totalDist += d;
                            if (inCov)
                            {
                                covDist += d;
                                covSegs.Add((prevWp.Coord, wp.Coord));
                            }
                            else
                            {
                                transitDist += d;
                                transSegs.Add((prevWp.Coord, wp.Coord));
                            }
                        }
                        if (tp.CoordType == CoordType.SurveyEntry) inCov = true;
                        else if (tp.CoordType == CoordType.SurveyExit) inCov = false;
                        waypoints.Add(wp);
                    }
                }

                double transitionDist = 0.0;
                if ((useHomeLegs || gIdx > 0) && waypoints.Count > 0)
                {
                    double dStart = GeoMath.Distance(home, waypoints[0].Coord);
                    if (dStart > 0.05) transitionDist += dStart;
                }
                if ((useHomeLegs || gIdx + 1 < totalBatteries) && waypoints.Count > 0)
                {
                    double dEnd = GeoMath.Distance(waypoints[waypoints.Count - 1].Coord, home);
                    if (dEnd > 0.05) transitionDist += dEnd;
                }
                totalDist += transitionDist;
                transitDist += transitionDist;

                double hoverDelay = hoverMode ? (hoverShots + transects.Count * 2) : 0.0;
                double estTime = totalDist / speed + hoverDelay;
                if (estTime > usableSec + 1e-6)
                {
                    outResult.Missions.Clear();
                    return outResult;
                }
                int camShots = hoverMode
                    ? (hoverShots + transects.Count * 2)
                    : (triggerDist > 0.0 ? (int)Math.Floor(covDist / triggerDist) + transects.Count : 0);

                var partStats = new PlanStats
                {
                    TransectCount = transects.Count,
                    WaypointCount = waypoints.Count,
                    TotalDistance = totalDist,
                    CoverageDistance = covDist,
                    TransitDistance = transitDist,
                    TransitionDistance = transitionDist,
                    RawSurveyAreaSqm = result.Stats?.RawSurveyAreaSqm ?? 0.0,
                    SurveyAreaSqm = result.Stats?.SurveyAreaSqm ?? 0.0,
                    EffectiveAreaSqm = result.Stats?.EffectiveAreaSqm ?? 0.0,
                    CameraShots = camShots,
                    HoverDelaySeconds = hoverDelay,
                    EstimatedTimeSeconds = estTime,
                };

                var partResult = new PlanResult
                {
                    Ok = true,
                    ObstacleAvoidanceActive = result.ObstacleAvoidanceActive,
                    Transects = transects,
                    Waypoints = waypoints,
                    CoverageSegments = covSegs,
                    TransitSegments = transSegs,
                    ApproachPoints = approachPts,
                    DeparturePoints = departurePts,
                    ExpandedObstacleRings = result.ExpandedObstacleRings,
                    EffectiveSurveyRings = result.EffectiveSurveyRings,
                    AdjustedVertices = result.AdjustedVertices,
                    BoundaryAdjusted = result.BoundaryAdjusted,
                    StartVertexIndex = result.StartVertexIndex,
                    AutoOptimized = result.AutoOptimized,
                    OptimalAngle = result.OptimalAngle,
                    EvaluatedCandidates = result.EvaluatedCandidates,
                    Stats = partStats,
                };

                outResult.Missions.Add(new BatteryMissionPart
                {
                    Index = gIdx + 1,
                    Color = BatteryPalette[gIdx % BatteryPalette.Length],
                    HomePosition = home,
                    Result = partResult,
                    Transects = transects,
                    Waypoints = waypoints,
                    CoverageSegments = covSegs,
                    TransitSegments = transSegs,
                    ApproachPoints = approachPts,
                    DeparturePoints = departurePts,
                    TotalDistance = totalDist,
                    CoverageDistance = covDist,
                    EstimatedTimeSeconds = estTime,
                    WaypointCount = waypoints.Count,
                    TransectCount = transects.Count,
                    CameraShots = camShots,
                });
            }

            outResult.Ok = true;
            outResult.BatteryCount = outResult.Missions.Count;
            return outResult;
        }

        public static SimulationTrack? BuildSimulationTrack(PlanResult result, SurveyOptions? options = null)
        {
            if (!result.Ok || result.Waypoints.Count < 2) return null;
            SurveyOptions opts = options ?? new SurveyOptions();
            double speed = Math.Max(0.5, opts.Speed > 0.0 ? opts.Speed : 6.0);

            var rawPoints = new List<(GeoPoint Coord, string Label, int Seq, CoordType CType, string Role)>();
            PlannedWaypoint firstWp = result.Waypoints[0];
            PlannedWaypoint lastWp = result.Waypoints[result.Waypoints.Count - 1];

            if (opts.HomePosition.HasValue && opts.RouteApproach && GeoMath.Distance(opts.HomePosition.Value, firstWp.Coord) > 0.05)
            {
                rawPoints.Add((opts.HomePosition.Value, "Home", 0, CoordType.Interior, "home-start"));
            }

            int firstBody = 0;
            while (firstBody < result.Waypoints.Count && result.Waypoints[firstBody].CoordType == CoordType.Interior) firstBody++;
            int lastBody = result.Waypoints.Count - 1;
            while (lastBody >= 0 && result.Waypoints[lastBody].CoordType == CoordType.Interior) lastBody--;

            for (int i = 0; i < result.Waypoints.Count; i++)
            {
                PlannedWaypoint wp = result.Waypoints[i];
                string role = i < firstBody ? "approach-wp" : (i > lastBody ? "return-wp" : "waypoint");
                rawPoints.Add((wp.Coord, $"WP {wp.Seq}", wp.Seq, wp.CoordType, role));
            }

            if (opts.HomePosition.HasValue && opts.RouteReturn && GeoMath.Distance(lastWp.Coord, opts.HomePosition.Value) > 0.05)
            {
                rawPoints.Add((opts.HomePosition.Value, "Home (RTL)", lastWp.Seq + 1, CoordType.Interior, "home-end"));
            }

            if (rawPoints.Count < 2) return null;

            var track = new SimulationTrack { Speed = speed };
            double cumDist = 0.0, cumTime = 0.0;
            bool inCoverage = false;

            for (int i = 0; i < rawPoints.Count; i++)
            {
                var rp = rawPoints[i];
                if (i == 0)
                {
                    double hold = opts.HoverAndCapture && rp.CType == CoordType.SurveyEntry ? 1.0 : 0.0;
                    track.Points.Add(new SimulationPoint
                    {
                        Index = 0, Coord = rp.Coord, Label = rp.Label, Seq = rp.Seq, CoordType = rp.CType,
                        Role = rp.Role, CumulativeDistance = 0.0, ArrivalTime = 0.0, DepartureTime = hold, HoldSeconds = hold,
                    });
                    cumTime += hold;
                }
                else
                {
                    SimulationPoint prev = track.Points[track.Points.Count - 1];
                    double dist = GeoMath.Distance(prev.Coord, rp.Coord);
                    double bearing = dist > 1e-4 ? GeoMath.Azimuth(prev.Coord, rp.Coord) : (track.Legs.Count > 0 ? track.Legs[track.Legs.Count - 1].Bearing : 0.0);
                    double travelTime = dist / speed;

                    string phase;
                    if (prev.Role == "home-start" || prev.Role == "approach-wp" || rp.Role == "approach-wp") phase = "approach";
                    else if (rp.Role == "home-end" || rp.Role == "return-wp" || prev.Role == "return-wp") phase = "return";
                    else if (inCoverage && (rp.CType == CoordType.SurveyExit || rp.CType == CoordType.InteriorHoverTrigger)) phase = "coverage";
                    else if ((prev.CoordType == CoordType.Turnaround && rp.CType == CoordType.SurveyEntry) ||
                             (prev.CoordType == CoordType.SurveyExit && rp.CType == CoordType.Turnaround)) phase = "turnaround";
                    else phase = "detour";

                    double startDist = cumDist, startTime = cumTime;
                    cumDist += dist;
                    cumTime += travelTime;

                    bool isCapture = opts.HoverAndCapture &&
                        (rp.CType == CoordType.SurveyEntry || rp.CType == CoordType.SurveyExit || rp.CType == CoordType.InteriorHoverTrigger);
                    double hold = isCapture ? 1.0 : 0.0;

                    var node = new SimulationPoint
                    {
                        Index = i, Coord = rp.Coord, Label = rp.Label, Seq = rp.Seq, CoordType = rp.CType, Role = rp.Role,
                        CumulativeDistance = cumDist, ArrivalTime = cumTime, DepartureTime = cumTime + hold, HoldSeconds = hold,
                    };
                    track.Points.Add(node);
                    track.Legs.Add(new SimulationLeg
                    {
                        Index = track.Legs.Count, Start = prev, End = node, Distance = dist, Bearing = bearing, Phase = phase,
                        StartDistance = startDist, EndDistance = cumDist, StartTime = startTime, EndTime = cumTime,
                    });
                    cumTime += hold;
                }

                if (rp.CType == CoordType.SurveyEntry) inCoverage = true;
                else if (rp.CType == CoordType.SurveyExit) inCoverage = false;
            }

            track.TotalDistance = cumDist;
            track.TotalTime = cumTime;
            return track;
        }

        public static SimulationSample? SampleSimulationTrack(SimulationTrack track, double elapsedSeconds)
        {
            if (track.Legs.Count == 0) return null;
            double tSec = Clamp(elapsedSeconds, 0.0, track.TotalTime);

            for (int i = 0; i < track.Points.Count; i++)
            {
                SimulationPoint pt = track.Points[i];
                if (pt.HoldSeconds > 0.0 && pt.ArrivalTime <= tSec && tSec < pt.DepartureTime)
                {
                    SimulationLeg legRef = i < track.Legs.Count ? track.Legs[i] : track.Legs[track.Legs.Count - 1];
                    return new SimulationSample
                    {
                        Coord = pt.Coord, Bearing = legRef.Bearing, Phase = "hover", Holding = true,
                        LegIndex = Math.Min(i, track.Legs.Count - 1), Leg = legRef, LegProgress = i < track.Legs.Count ? 0.0 : 1.0,
                        TraveledDistance = pt.CumulativeDistance, ElapsedTime = tSec,
                        Progress = track.TotalTime > 0.0 ? tSec / track.TotalTime : 0.0, FromPoint = pt, ToPoint = pt,
                    };
                }
            }

            SimulationLeg activeLeg = track.Legs[track.Legs.Count - 1];
            foreach (SimulationLeg leg in track.Legs)
            {
                if (tSec <= leg.EndTime + 1e-9)
                {
                    activeLeg = leg;
                    break;
                }
            }

            double dur = activeLeg.EndTime - activeLeg.StartTime;
            double frac = dur > 1e-9 ? Clamp((tSec - activeLeg.StartTime) / dur, 0.0, 1.0) : 1.0;
            GeoPoint coord = activeLeg.Distance > 0.01
                ? GeoMath.AtDistanceAndAzimuth(activeLeg.Start.Coord, activeLeg.Distance * frac, activeLeg.Bearing)
                : new GeoPoint(
                    activeLeg.Start.Coord.Lat + (activeLeg.End.Coord.Lat - activeLeg.Start.Coord.Lat) * frac,
                    activeLeg.Start.Coord.Lon + (activeLeg.End.Coord.Lon - activeLeg.Start.Coord.Lon) * frac);

            return new SimulationSample
            {
                Coord = coord, Bearing = activeLeg.Bearing, Phase = activeLeg.Phase, Holding = false,
                LegIndex = activeLeg.Index, Leg = activeLeg, LegProgress = frac,
                TraveledDistance = activeLeg.StartDistance + activeLeg.Distance * frac, ElapsedTime = tSec,
                Progress = track.TotalTime > 0.0 ? tSec / track.TotalTime : 0.0,
                FromPoint = activeLeg.Start, ToPoint = activeLeg.End,
            };
        }
    }
}
