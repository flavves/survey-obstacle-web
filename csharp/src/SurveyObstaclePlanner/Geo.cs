using System;
using System.Collections.Generic;

namespace SurveyObstaclePlanner
{
    public static class GeoMath
    {
        public const double Wgs84A = 6378137.0;
        public const double Wgs84F = 1.0 / 298.257223563;
        public const double Wgs84E2 = Wgs84F * (2.0 - Wgs84F);
        public const double Wgs84B = Wgs84A * (1.0 - Wgs84F);
        public const double EarthMeanRadius = 6371007.2;
        private const double DegToRad = Math.PI / 180.0;
        private const double RadToDeg = 180.0 / Math.PI;

        public static (double X, double Y, double Z) GeodeticToEcef(double latDeg, double lonDeg, double alt = 0.0)
        {
            double lat = latDeg * DegToRad;
            double lon = lonDeg * DegToRad;
            double sinLat = Math.Sin(lat);
            double cosLat = Math.Cos(lat);
            double sinLon = Math.Sin(lon);
            double cosLon = Math.Cos(lon);
            double nVal = Wgs84A / Math.Sqrt(1.0 - Wgs84E2 * sinLat * sinLat);
            return (
                (nVal + alt) * cosLat * cosLon,
                (nVal + alt) * cosLat * sinLon,
                (nVal * (1.0 - Wgs84E2) + alt) * sinLat
            );
        }

        public static (double LatDeg, double LonDeg, double Alt) EcefToGeodetic(double x, double y, double z)
        {
            double lon = Math.Atan2(y, x);
            double p = Math.Sqrt(x * x + y * y);
            if (p < 1e-12)
            {
                double poleLat = z >= 0.0 ? Math.PI * 0.5 : -Math.PI * 0.5;
                double poleAlt = Math.Abs(z) - Wgs84B;
                return (poleLat * RadToDeg, lon * RadToDeg, poleAlt);
            }

            double ep2 = (Wgs84A * Wgs84A - Wgs84B * Wgs84B) / (Wgs84B * Wgs84B);
            double theta = Math.Atan2(z * Wgs84A, p * Wgs84B);
            double sinT = Math.Sin(theta);
            double cosT = Math.Cos(theta);
            double lat = Math.Atan2(
                z + ep2 * Wgs84B * sinT * sinT * sinT,
                p - Wgs84E2 * Wgs84A * cosT * cosT * cosT
            );

            for (int i = 0; i < 2; i++)
            {
                double s = Math.Sin(lat);
                double n = Wgs84A / Math.Sqrt(1.0 - Wgs84E2 * s * s);
                lat = Math.Atan2(z + Wgs84E2 * n * s, p);
            }

            double sinLat = Math.Sin(lat);
            double cosLat = Math.Cos(lat);
            double nVal = Wgs84A / Math.Sqrt(1.0 - Wgs84E2 * sinLat * sinLat);
            double alt = Math.Abs(cosLat) > 1e-10
                ? p / cosLat - nVal
                : Math.Abs(z) / Math.Abs(sinLat) - nVal * (1.0 - Wgs84E2);
            return (lat * RadToDeg, lon * RadToDeg, alt);
        }

        public static double Distance(GeoPoint a, GeoPoint b)
        {
            if (a.Lat == b.Lat && a.Lon == b.Lon) return 0.0;
            double lat1 = a.Lat * DegToRad;
            double lat2 = b.Lat * DegToRad;
            double dLat = lat2 - lat1;
            double dLon = (b.Lon - a.Lon) * DegToRad;
            double sLat = Math.Sin(dLat * 0.5);
            double sLon = Math.Sin(dLon * 0.5);
            double h = sLat * sLat + Math.Cos(lat1) * Math.Cos(lat2) * sLon * sLon;
            return 2.0 * EarthMeanRadius * Math.Asin(Math.Min(1.0, Math.Sqrt(h)));
        }

        public static double Azimuth(GeoPoint a, GeoPoint b)
        {
            double lat1 = a.Lat * DegToRad;
            double lat2 = b.Lat * DegToRad;
            double dLon = (b.Lon - a.Lon) * DegToRad;
            double y = Math.Sin(dLon) * Math.Cos(lat2);
            double x = Math.Cos(lat1) * Math.Sin(lat2) - Math.Sin(lat1) * Math.Cos(lat2) * Math.Cos(dLon);
            double az = Math.Atan2(y, x) * RadToDeg;
            if (az < 0.0) az += 360.0;
            return az;
        }

        public static GeoPoint AtDistanceAndAzimuth(GeoPoint coord, double distanceM, double azimuthDeg)
        {
            double lat1 = coord.Lat * DegToRad;
            double lon1 = coord.Lon * DegToRad;
            double az = azimuthDeg * DegToRad;
            double dr = distanceM / EarthMeanRadius;
            double sinLat1 = Math.Sin(lat1);
            double cosLat1 = Math.Cos(lat1);
            double sinDr = Math.Sin(dr);
            double cosDr = Math.Cos(dr);
            double arg = sinLat1 * cosDr + cosLat1 * sinDr * Math.Cos(az);
            if (arg < -1.0) arg = -1.0;
            else if (arg > 1.0) arg = 1.0;
            double lat2 = Math.Asin(arg);
            double lon2 = lon1 + Math.Atan2(Math.Sin(az) * sinDr * cosLat1, cosDr - sinLat1 * Math.Sin(lat2));
            double lonDeg = ((lon2 * RadToDeg + 540.0) % 360.0 + 360.0) % 360.0 - 180.0;
            return new GeoPoint(lat2 * RadToDeg, lonDeg);
        }

        public static List<GeoPoint> CircleToGeoRing(GeoPoint center, double radiusM, int sides = 36)
        {
            int n = Math.Max(3, sides);
            var ring = new List<GeoPoint>(n + 1);
            for (int i = 0; i <= n; i++)
            {
                ring.Add(AtDistanceAndAzimuth(center, radiusM, (360.0 * i) / n));
            }
            return ring;
        }
    }

    public sealed class LocalProjection
    {
        private readonly double _sinLat;
        private readonly double _cosLat;
        private readonly double _sinLon;
        private readonly double _cosLon;
        private readonly double _refX;
        private readonly double _refY;
        private readonly double _refZ;

        public GeoPoint Origin { get; }

        public LocalProjection(GeoPoint origin)
        {
            Origin = origin;
            double lat0 = origin.Lat * (Math.PI / 180.0);
            double lon0 = origin.Lon * (Math.PI / 180.0);
            _sinLat = Math.Sin(lat0);
            _cosLat = Math.Cos(lat0);
            _sinLon = Math.Sin(lon0);
            _cosLon = Math.Cos(lon0);
            (_refX, _refY, _refZ) = GeoMath.GeodeticToEcef(origin.Lat, origin.Lon, 0.0);
        }

        public Point2D ToLocal(GeoPoint coord)
        {
            if (coord.Lat == Origin.Lat && coord.Lon == Origin.Lon)
            {
                return new Point2D(0.0, 0.0);
            }
            var (px, py, pz) = GeoMath.GeodeticToEcef(coord.Lat, coord.Lon, 0.0);
            double dx = px - _refX;
            double dy = py - _refY;
            double dz = pz - _refZ;
            double east = -_sinLon * dx + _cosLon * dy;
            double north = -_sinLat * _cosLon * dx - _sinLat * _sinLon * dy + _cosLat * dz;
            return new Point2D(east, north);
        }

        public GeoPoint ToGeo(Point2D point)
        {
            double east = point.X;
            double north = point.Y;
            double dx = -_sinLon * east - _sinLat * _cosLon * north;
            double dy = _cosLon * east - _sinLat * _sinLon * north;
            double dz = _cosLat * north;
            var (lat, lon, _) = GeoMath.EcefToGeodetic(_refX + dx, _refY + dy, _refZ + dz);
            return new GeoPoint(lat, lon);
        }
    }
}
