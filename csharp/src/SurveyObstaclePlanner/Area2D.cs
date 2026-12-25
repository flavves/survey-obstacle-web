using System;
using System.Collections.Generic;
using Clipper2Lib;

namespace SurveyObstaclePlanner
{
    public sealed class Area2D
    {
        private const double ClipperScale = 100000.0;
        private const double InvClipperScale = 1.0 / ClipperScale;
        private const double MinAreaScaled = 1e-10 * ClipperScale * ClipperScale;

        private readonly Paths64 _paths;

        private Area2D(Paths64 paths)
        {
            _paths = paths;
        }

        public static Area2D Empty { get; } = new Area2D(new Paths64());

        public static double SignedPolygonArea(IReadOnlyList<Point2D> pts)
        {
            int n = pts.Count;
            if (n < 3) return 0.0;
            double area2 = 0.0;
            for (int i = 0; i < n; i++)
            {
                Point2D a = pts[i];
                Point2D b = pts[(i + 1) % n];
                area2 += a.X * b.Y - b.X * a.Y;
            }
            return area2 * 0.5;
        }

        private static Point64 ToC64(Point2D pt) =>
            new Point64((long)Math.Round(pt.X * ClipperScale), (long)Math.Round(pt.Y * ClipperScale));

        private static Point2D FromC64(Point64 pt) =>
            new Point2D(pt.X * InvClipperScale, pt.Y * InvClipperScale);

        private static Path64 ToPath64(IReadOnlyList<Point2D> ring)
        {
            var path = new Path64(ring.Count);
            for (int i = 0; i < ring.Count; i++)
            {
                path.Add(ToC64(ring[i]));
            }
            return path;
        }

        private static List<Point2D> FromPath64(Path64 path)
        {
            var ring = new List<Point2D>(path.Count);
            for (int i = 0; i < path.Count; i++)
            {
                ring.Add(FromC64(path[i]));
            }
            return ring;
        }

        private static Paths64 CleanPaths(Paths64 raw)
        {
            var outPaths = new Paths64();
            foreach (Path64 p in raw)
            {
                if (p.Count >= 3 && Math.Abs(Clipper.Area(p)) > MinAreaScaled)
                {
                    outPaths.Add(p);
                }
            }
            return outPaths;
        }

        public static Area2D FromPolygon(IReadOnlyList<Point2D> ring)
        {
            if (ring.Count < 3) return Empty;
            Path64 path = ToPath64(ring);
            if (Clipper.Area(path) < 0.0) path.Reverse();
            return new Area2D(CleanPaths(Clipper.Union(new Paths64 { path }, FillRule.NonZero)));
        }

        public static Area2D FromOrientedRingPositive(IReadOnlyList<Point2D> ring, bool originalCcw)
        {
            if (ring.Count < 3) return Empty;
            Path64 path = ToPath64(ring);
            if (!originalCcw) path.Reverse();
            return new Area2D(CleanPaths(Clipper.Union(new Paths64 { path }, FillRule.Positive)));
        }

        public static Area2D FromRect(double minX, double minY, double maxX, double maxY)
        {
            if (maxX <= minX || maxY <= minY) return Empty;
            return FromPolygon(new[]
            {
                new Point2D(minX, minY),
                new Point2D(maxX, minY),
                new Point2D(maxX, maxY),
                new Point2D(minX, maxY),
            });
        }

        public static Area2D UnionAll(IEnumerable<Area2D> areas)
        {
            var combined = new Paths64();
            foreach (Area2D a in areas)
            {
                if (!a.IsEmpty)
                {
                    combined.AddRange(a._paths);
                }
            }
            if (combined.Count == 0) return Empty;
            return new Area2D(CleanPaths(Clipper.Union(combined, FillRule.NonZero)));
        }

        public bool IsEmpty => _paths.Count == 0;

        public double TotalAreaSqMeters()
        {
            double totalScaled = 0.0;
            foreach (Path64 p in _paths)
            {
                totalScaled += Clipper.Area(p);
            }
            return Math.Max(0.0, totalScaled * (InvClipperScale * InvClipperScale));
        }

        public Bounds2D? BoundingRect()
        {
            if (_paths.Count == 0) return null;
            long minX = long.MaxValue;
            long minY = long.MaxValue;
            long maxX = long.MinValue;
            long maxY = long.MinValue;
            foreach (Path64 path in _paths)
            {
                foreach (Point64 pt in path)
                {
                    if (pt.X < minX) minX = pt.X;
                    if (pt.Y < minY) minY = pt.Y;
                    if (pt.X > maxX) maxX = pt.X;
                    if (pt.Y > maxY) maxY = pt.Y;
                }
            }
            if (minX <= maxX && minY <= maxY)
            {
                return new Bounds2D(
                    minX * InvClipperScale,
                    minY * InvClipperScale,
                    maxX * InvClipperScale,
                    maxY * InvClipperScale
                );
            }
            return null;
        }

        public List<List<Point2D>> Rings()
        {
            var result = new List<List<Point2D>>(_paths.Count);
            foreach (Path64 p in _paths)
            {
                if (p.Count >= 3) result.Add(FromPath64(p));
            }
            return result;
        }

        public List<List<Point2D>> OuterRings()
        {
            var result = new List<List<Point2D>>();
            foreach (Path64 p in _paths)
            {
                if (p.Count >= 3 && Clipper.Area(p) > 0.0) result.Add(FromPath64(p));
            }
            return result;
        }

        public Area2D United(Area2D other)
        {
            if (IsEmpty) return other;
            if (other.IsEmpty) return this;
            return new Area2D(CleanPaths(Clipper.Union(_paths, other._paths, FillRule.NonZero)));
        }

        public Area2D Subtracted(Area2D other)
        {
            if (IsEmpty || other.IsEmpty) return this;
            return new Area2D(CleanPaths(Clipper.Difference(_paths, other._paths, FillRule.NonZero)));
        }

        public bool Intersects(Area2D other)
        {
            if (IsEmpty || other.IsEmpty) return false;
            Bounds2D? a = BoundingRect();
            Bounds2D? b = other.BoundingRect();
            if (!a.HasValue || !b.HasValue) return false;
            if (a.Value.MaxX < b.Value.MinX || b.Value.MaxX < a.Value.MinX ||
                a.Value.MaxY < b.Value.MinY || b.Value.MaxY < a.Value.MinY)
            {
                return false;
            }
            return CleanPaths(Clipper.Intersect(_paths, other._paths, FillRule.NonZero)).Count > 0;
        }

        public Area2D Expanded(double distance, double miterLimit = 2.0)
        {
            if (distance <= 0.0 || IsEmpty) return this;
            double ml = Math.Max(2.0, miterLimit);
            Paths64 inflated = Clipper.InflatePaths(_paths, distance * ClipperScale, JoinType.Miter, EndType.Polygon, ml);
            return new Area2D(CleanPaths(Clipper.Union(_paths, inflated, FillRule.NonZero)));
        }

        public Area2D Shrunk(double distance, double miterLimit = 2.5)
        {
            if (distance <= 0.0 || IsEmpty) return this;
            double ml = Math.Max(2.0, miterLimit);
            Paths64 deflated = Clipper.InflatePaths(_paths, -distance * ClipperScale, JoinType.Miter, EndType.Polygon, ml);
            return new Area2D(CleanPaths(Clipper.Union(deflated, FillRule.NonZero)));
        }

        public bool Contains(Point2D point)
        {
            if (_paths.Count == 0) return false;
            Point64 pt = ToC64(point);
            int nesting = 0;
            foreach (Path64 path in _paths)
            {
                PointInPolygonResult res = Clipper.PointInPolygon(pt, path);
                if (res == PointInPolygonResult.IsOn) return true;
                if (res == PointInPolygonResult.IsInside)
                {
                    nesting += Clipper.Area(path) >= 0.0 ? 1 : -1;
                }
            }
            return nesting > 0;
        }
    }
}
