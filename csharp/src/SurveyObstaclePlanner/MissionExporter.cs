using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

namespace SurveyObstaclePlanner
{
    public static class MissionExporter
    {
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

        private static string F(double v, int digits) => v.ToString("F" + digits, Inv);

        private static string XmlEscape(string input)
        {
            var sb = new StringBuilder(input.Length);
            foreach (char ch in input)
            {
                switch (ch)
                {
                    case '&': sb.Append("&amp;"); break;
                    case '<': sb.Append("&lt;"); break;
                    case '>': sb.Append("&gt;"); break;
                    case '"': sb.Append("&quot;"); break;
                    case '\'': sb.Append("&apos;"); break;
                    default: sb.Append(ch); break;
                }
            }
            return sb.ToString();
        }

        private static string JsonEscape(string input)
        {
            var sb = new StringBuilder(input.Length + 2);
            sb.Append('"');
            foreach (char ch in input)
            {
                switch (ch)
                {
                    case '"': sb.Append("\\\""); break;
                    case '\\': sb.Append("\\\\"); break;
                    case '\b': sb.Append("\\b"); break;
                    case '\f': sb.Append("\\f"); break;
                    case '\n': sb.Append("\\n"); break;
                    case '\r': sb.Append("\\r"); break;
                    case '\t': sb.Append("\\t"); break;
                    default: sb.Append(ch); break;
                }
            }
            sb.Append('"');
            return sb.ToString();
        }

        private static string FmtKmlCoord(GeoPoint c, double alt) => $"{F(c.Lon, 7)},{F(c.Lat, 7)},{F(alt, 2)}";

        private static string FmtKmlRing(IReadOnlyList<GeoPoint> ring, double alt)
        {
            if (ring.Count == 0) return string.Empty;
            var sb = new StringBuilder();
            for (int i = 0; i < ring.Count; i++)
            {
                if (i > 0) sb.Append(' ');
                sb.Append(FmtKmlCoord(ring[i], alt));
            }
            GeoPoint first = ring[0];
            GeoPoint last = ring[ring.Count - 1];
            if (first.Lat != last.Lat || first.Lon != last.Lon)
            {
                sb.Append(' ').Append(FmtKmlCoord(first, alt));
            }
            return sb.ToString();
        }

        private static string FmtGeoJsonRing(IReadOnlyList<GeoPoint> ring)
        {
            var sb = new StringBuilder("[");
            for (int i = 0; i < ring.Count; i++)
            {
                if (i > 0) sb.Append(',');
                sb.Append('[').Append(F(ring[i].Lon, 7)).Append(',').Append(F(ring[i].Lat, 7)).Append(']');
            }
            if (ring.Count > 0)
            {
                GeoPoint first = ring[0];
                GeoPoint last = ring[ring.Count - 1];
                if (first.Lat != last.Lat || first.Lon != last.Lon)
                {
                    sb.Append(",[").Append(F(first.Lon, 7)).Append(',').Append(F(first.Lat, 7)).Append(']');
                }
            }
            sb.Append(']');
            return sb.ToString();
        }

        public static string ExportKml(PlanResult result, MissionInput mission)
        {
            SurveyOptions opts = mission.Options;
            string docName = string.IsNullOrEmpty(mission.Name) ? "Survey Route" : mission.Name;
            double alt = opts.Altitude;
            double totalDist = result.Stats?.TotalDistance ?? 0.0;

            var sb = new StringBuilder();
            sb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
            sb.Append("<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n");
            sb.Append("  <Document>\n");
            sb.Append($"    <name>{XmlEscape(docName)}</name>\n");
            sb.Append($"    <description>Angle: {F(opts.GridAngle, 1)} deg | Spacing: {F(opts.Spacing, 1)} m | Clearance: {F(opts.Clearance, 1)} m | Altitude: {F(alt, 1)} m | Total: {F(totalDist, 1)} m</description>\n");
            sb.Append("    <Style id=\"surveyAreaStyle\">\n      <LineStyle><color>ffeb9b25</color><width>2.5</width></LineStyle>\n      <PolyStyle><color>28eb9b25</color></PolyStyle>\n    </Style>\n");
            sb.Append("    <Style id=\"obstacleStyle\">\n      <LineStyle><color>ff4444ef</color><width>2.5</width></LineStyle>\n      <PolyStyle><color>554444ef</color></PolyStyle>\n    </Style>\n");
            sb.Append("    <Style id=\"flightPathStyle\">\n      <LineStyle><color>ff24d4ff</color><width>3.5</width></LineStyle>\n    </Style>\n");

            if (result.Waypoints.Count >= 2)
            {
                var coords = new List<string>();
                if (opts.HomePosition.HasValue && opts.RouteApproach && opts.HomePosition.Value != result.Waypoints[0].Coord)
                {
                    coords.Add(FmtKmlCoord(opts.HomePosition.Value, alt));
                }
                foreach (PlannedWaypoint wp in result.Waypoints) coords.Add(FmtKmlCoord(wp.Coord, alt));
                if (opts.HomePosition.HasValue && opts.RouteReturn &&
                    opts.HomePosition.Value != result.Waypoints[result.Waypoints.Count - 1].Coord)
                {
                    coords.Add(FmtKmlCoord(opts.HomePosition.Value, alt));
                }
                sb.Append("    <Placemark>\n      <name>Flight Path</name>\n      <styleUrl>#flightPathStyle</styleUrl>\n      <LineString>\n        <tessellate>1</tessellate>\n        <altitudeMode>relativeToGround</altitudeMode>\n");
                sb.Append($"        <coordinates>{string.Join(" ", coords)}</coordinates>\n      </LineString>\n    </Placemark>\n");
            }

            if (mission.SurveyPolygon.Count >= 3)
            {
                sb.Append("    <Placemark>\n      <name>Survey Area</name>\n      <styleUrl>#surveyAreaStyle</styleUrl>\n      <Polygon>\n        <tessellate>1</tessellate>\n");
                sb.Append($"        <outerBoundaryIs><LinearRing><coordinates>{FmtKmlRing(mission.SurveyPolygon, 0.0)}</coordinates></LinearRing></outerBoundaryIs>\n      </Polygon>\n    </Placemark>\n");
            }

            for (int i = 0; i < mission.Obstacles.Count; i++)
            {
                Obstacle obs = mission.Obstacles[i];
                if (obs.Inclusion) continue;
                IReadOnlyList<GeoPoint>? ring = null;
                if (obs is PolygonObstacle p) ring = p.Vertices;
                else if (obs is CircleObstacle c) ring = GeoMath.CircleToGeoRing(c.Center, c.Radius, 36);
                if (ring == null || ring.Count < 3) continue;
                string name = string.IsNullOrEmpty(obs.Name) ? $"Obstacle #{i + 1}" : obs.Name;
                sb.Append($"    <Placemark>\n      <name>{XmlEscape(name)}</name>\n      <styleUrl>#obstacleStyle</styleUrl>\n      <Polygon>\n        <tessellate>1</tessellate>\n");
                sb.Append($"        <outerBoundaryIs><LinearRing><coordinates>{FmtKmlRing(ring, 0.0)}</coordinates></LinearRing></outerBoundaryIs>\n      </Polygon>\n    </Placemark>\n");
            }

            sb.Append("    <Folder>\n      <name>Waypoints</name>\n");
            foreach (PlannedWaypoint wp in result.Waypoints)
            {
                sb.Append($"      <Placemark>\n        <name>WP {wp.Seq}</name>\n        <description>{wp.CoordType.ToWireString()}</description>\n        <Point>\n          <altitudeMode>relativeToGround</altitudeMode>\n          <coordinates>{FmtKmlCoord(wp.Coord, wp.Altitude)}</coordinates>\n        </Point>\n      </Placemark>\n");
            }
            sb.Append("    </Folder>\n  </Document>\n</kml>\n");
            return sb.ToString();
        }

        public static string ExportGeoJson(PlanResult result, MissionInput mission)
        {
            var feats = new List<string>();
            if (mission.SurveyPolygon.Count >= 3)
            {
                feats.Add($"    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"surveyArea\"}},\"geometry\":{{\"type\":\"Polygon\",\"coordinates\":[{FmtGeoJsonRing(mission.SurveyPolygon)}]}}}}");
            }

            for (int i = 0; i < mission.Obstacles.Count; i++)
            {
                Obstacle obs = mission.Obstacles[i];
                string name = string.IsNullOrEmpty(obs.Name) ? $"Obstacle #{i + 1}" : obs.Name;
                string incl = obs.Inclusion ? "true" : "false";
                if (obs is PolygonObstacle p && p.Vertices.Count >= 3)
                {
                    feats.Add($"    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"obstacle\",\"type\":\"polygon\",\"name\":{JsonEscape(name)},\"inclusion\":{incl}}},\"geometry\":{{\"type\":\"Polygon\",\"coordinates\":[{FmtGeoJsonRing(p.Vertices)}]}}}}");
                }
                else if (obs is CircleObstacle c)
                {
                    feats.Add($"    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"obstacle\",\"type\":\"circle\",\"name\":{JsonEscape(name)},\"radius\":{F(c.Radius, 3)},\"inclusion\":{incl}}},\"geometry\":{{\"type\":\"Point\",\"coordinates\":[{F(c.Center.Lon, 7)},{F(c.Center.Lat, 7)}]}}}}");
                }
            }

            if (result.Waypoints.Count >= 2)
            {
                string coords = string.Join(",", result.Waypoints.Select(wp => $"[{F(wp.Coord.Lon, 7)},{F(wp.Coord.Lat, 7)},{F(wp.Altitude, 2)}]"));
                double total = result.Stats?.TotalDistance ?? 0.0;
                double cov = result.Stats?.CoverageDistance ?? 0.0;
                feats.Add($"    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"flightPath\",\"totalDistance\":{F(total, 2)},\"coverageDistance\":{F(cov, 2)}}},\"geometry\":{{\"type\":\"LineString\",\"coordinates\":[{coords}]}}}}");
            }

            foreach (PlannedWaypoint wp in result.Waypoints)
            {
                feats.Add($"    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"waypoint\",\"seq\":{wp.Seq},\"coordType\":{JsonEscape(wp.CoordType.ToWireString())},\"transectIndex\":{wp.TransectIndex},\"altitude\":{F(wp.Altitude, 2)}}},\"geometry\":{{\"type\":\"Point\",\"coordinates\":[{F(wp.Coord.Lon, 7)},{F(wp.Coord.Lat, 7)},{F(wp.Altitude, 2)}]}}}}");
            }

            if (mission.Options.HomePosition.HasValue)
            {
                GeoPoint h = mission.Options.HomePosition.Value;
                feats.Add($"    {{\"type\":\"Feature\",\"properties\":{{\"role\":\"home\"}},\"geometry\":{{\"type\":\"Point\",\"coordinates\":[{F(h.Lon, 7)},{F(h.Lat, 7)}]}}}}");
            }

            return $"{{\n  \"type\": \"FeatureCollection\",\n  \"features\": [\n{string.Join(",\n", feats)}\n  ]\n}}\n";
        }

        public static string ExportQgcPlan(PlanResult result, MissionInput mission)
        {
            SurveyOptions opts = mission.Options;
            GeoPoint home = opts.HomePosition
                ?? (result.Waypoints.Count > 0
                    ? result.Waypoints[0].Coord
                    : (mission.SurveyPolygon.Count > 0 ? mission.SurveyPolygon[0] : new GeoPoint(0, 0)));
            double speed = Math.Max(0.5, opts.Speed);
            double triggerDist = Math.Max(0.0, opts.TriggerDistance);

            var polyJson = new List<string>();
            var circJson = new List<string>();
            foreach (Obstacle obs in mission.Obstacles)
            {
                string incl = obs.Inclusion ? "true" : "false";
                if (obs is PolygonObstacle p && p.Vertices.Count >= 3)
                {
                    string coords = string.Join(",", p.Vertices.Select(v => $"[{F(v.Lat, 7)},{F(v.Lon, 7)}]"));
                    polyJson.Add($"      {{\"inclusion\": {incl}, \"version\": 1, \"polygon\": [{coords}]}}");
                }
                else if (obs is CircleObstacle c && c.Radius > 0.0)
                {
                    circJson.Add($"      {{\"inclusion\": {incl}, \"version\": 1, \"circle\": {{\"center\": [{F(c.Center.Lat, 7)},{F(c.Center.Lon, 7)}], \"radius\": {F(c.Radius, 3)}}}}}");
                }
            }

            var items = new List<string>();
            int jumpId = 1;
            void AddItem(int cmd, int frame, double p1, double p2, double p3, double p4, double p5, double p6, double p7)
            {
                items.Add($"      {{\"autoContinue\":true,\"command\":{cmd},\"doJumpId\":{jumpId++},\"frame\":{frame},\"params\":[{F(p1, 2)},{F(p2, 2)},{F(p3, 2)},{F(p4, 2)},{F(p5, 7)},{F(p6, 7)},{F(p7, 2)}],\"type\":\"SimpleItem\"}}");
            }

            foreach (PlannedWaypoint wp in result.Waypoints)
            {
                double hold = opts.HoverAndCapture &&
                    (wp.CoordType == CoordType.SurveyEntry || wp.CoordType == CoordType.SurveyExit || wp.CoordType == CoordType.InteriorHoverTrigger)
                    ? 1.0 : 0.0;
                AddItem(16, 3, hold, 0, 0, 0, wp.Coord.Lat, wp.Coord.Lon, wp.Altitude);
                if (!opts.HoverAndCapture && triggerDist > 0.0)
                {
                    if (wp.CoordType == CoordType.SurveyEntry) AddItem(206, 2, triggerDist, 0, 1, 0, 0, 0, 0);
                    else if (wp.CoordType == CoordType.SurveyExit) AddItem(206, 2, 0, 0, 0, 0, 0, 0, 0);
                }
            }
            if (opts.RouteReturn) AddItem(20, 2, 0, 0, 0, 0, 0, 0, 0);

            return
                "{\n" +
                "  \"fileType\": \"Plan\",\n" +
                "  \"groundStation\": \"SurveyObstaclePlannerDotNet\",\n" +
                "  \"version\": 1,\n" +
                "  \"geoFence\": {\n" +
                "    \"version\": 2,\n" +
                "    \"polygons\": [\n" + string.Join(",\n", polyJson) + "\n    ],\n" +
                "    \"circles\": [\n" + string.Join(",\n", circJson) + "\n    ]\n" +
                "  },\n" +
                "  \"mission\": {\n" +
                $"    \"cruiseSpeed\": {F(speed, 2)},\n" +
                "    \"firmwareType\": 12,\n" +
                "    \"globalPlanAltitudeMode\": 1,\n" +
                $"    \"hoverSpeed\": {F(speed, 2)},\n" +
                $"    \"plannedHomePosition\": [{F(home.Lat, 7)}, {F(home.Lon, 7)}, {F(home.Alt ?? 0.0, 2)}],\n" +
                "    \"vehicleType\": 2,\n" +
                "    \"version\": 2,\n" +
                "    \"items\": [\n" + string.Join(",\n", items) + "\n    ]\n" +
                "  },\n" +
                "  \"rallyPoints\": {\"points\": [], \"version\": 2}\n" +
                "}\n";
        }

        public static string ExportWaypoints(PlanResult result, MissionInput mission)
        {
            SurveyOptions opts = mission.Options;
            GeoPoint home = opts.HomePosition
                ?? (result.Waypoints.Count > 0
                    ? result.Waypoints[0].Coord
                    : (mission.SurveyPolygon.Count > 0 ? mission.SurveyPolygon[0] : new GeoPoint(0, 0)));
            double triggerDist = Math.Max(0.0, opts.TriggerDistance);

            var sb = new StringBuilder("QGC WPL 110\n");
            int seq = 0;
            void Emit(int current, int frame, int cmd, double p1, double p2, double p3, double p4, double lat, double lon, double alt)
            {
                sb.Append($"{seq++}\t{current}\t{frame}\t{cmd}\t{F(p1, 2)}\t{F(p2, 2)}\t{F(p3, 2)}\t{F(p4, 2)}\t{F(lat, 7)}\t{F(lon, 7)}\t{F(alt, 2)}\t1\n");
            }

            Emit(1, 0, 16, 0, 0, 0, 0, home.Lat, home.Lon, home.Alt ?? 0.0);
            foreach (PlannedWaypoint wp in result.Waypoints)
            {
                double hold = opts.HoverAndCapture &&
                    (wp.CoordType == CoordType.SurveyEntry || wp.CoordType == CoordType.SurveyExit || wp.CoordType == CoordType.InteriorHoverTrigger)
                    ? 1.0 : 0.0;
                Emit(0, 3, 16, hold, 0, 0, 0, wp.Coord.Lat, wp.Coord.Lon, wp.Altitude);
                if (!opts.HoverAndCapture && triggerDist > 0.0)
                {
                    if (wp.CoordType == CoordType.SurveyEntry) Emit(0, 2, 206, triggerDist, 0, 1, 0, 0, 0, 0);
                    else if (wp.CoordType == CoordType.SurveyExit) Emit(0, 2, 206, 0, 0, 0, 0, 0, 0, 0);
                }
            }
            if (opts.RouteReturn) Emit(0, 2, 20, 0, 0, 0, 0, 0, 0, 0);
            return sb.ToString();
        }
    }
}
