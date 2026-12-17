"""WGS84 Local Cartesian (NED) projection and spherical geodesic helpers."""

from __future__ import annotations

import math

from .models import GeoPoint

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
WGS84_B = WGS84_A * (1.0 - WGS84_F)
EARTH_MEAN_RADIUS = 6371007.2
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi

Point2D = tuple[float, float]


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt: float = 0.0) -> tuple[float, float, float]:
    """Convert WGS84 geodetic coordinates to ECEF meters."""
    lat = lat_deg * DEG_TO_RAD
    lon = lon_deg * DEG_TO_RAD
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    sin_lon = math.sin(lon)
    cos_lon = math.cos(lon)
    n_val = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return (
        (n_val + alt) * cos_lat * cos_lon,
        (n_val + alt) * cos_lat * sin_lon,
        (n_val * (1.0 - WGS84_E2) + alt) * sin_lat,
    )


def ecef_to_geodetic(x: float, y: float, z: float) -> tuple[float, float, float]:
    """Convert ECEF meters to WGS84 geodetic (lat_deg, lon_deg, alt)."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    if p < 1e-12:
        lat = math.pi / 2.0 if z >= 0.0 else -math.pi / 2.0
        alt = abs(z) - WGS84_B
        return (lat * RAD_TO_DEG, lon * RAD_TO_DEG, alt)

    ep2 = (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B)
    theta = math.atan2(z * WGS84_A, p * WGS84_B)
    sin_t = math.sin(theta)
    cos_t = math.cos(theta)
    lat = math.atan2(
        z + ep2 * WGS84_B * sin_t * sin_t * sin_t,
        p - WGS84_E2 * WGS84_A * cos_t * cos_t * cos_t,
    )
    for _ in range(2):
        sin_lat = math.sin(lat)
        n_val = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        lat = math.atan2(z + WGS84_E2 * n_val * sin_lat, p)

    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    n_val = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    alt = p / cos_lat - n_val if abs(cos_lat) > 1e-10 else abs(z) / abs(sin_lat) - n_val * (1.0 - WGS84_E2)
    return (lat * RAD_TO_DEG, lon * RAD_TO_DEG, alt)


class LocalProjection:
    """Local tangent plane projection matching QGroundControl's convertGeoToNed/convertNedToGeo.

    Local coordinates are `(x, y) = (east, north)` in meters, matching `QPointF(east, north)`
    used in `SurveyComplexItem.cc`.
    """

    def __init__(self, origin: GeoPoint) -> None:
        self.origin = origin
        lat0 = origin.lat * DEG_TO_RAD
        lon0 = origin.lon * DEG_TO_RAD
        self._sin_lat = math.sin(lat0)
        self._cos_lat = math.cos(lat0)
        self._sin_lon = math.sin(lon0)
        self._cos_lon = math.cos(lon0)
        self._ref_ecef = geodetic_to_ecef(origin.lat, origin.lon, 0.0)

    def to_local(self, coord: GeoPoint) -> Point2D:
        if coord.lat == self.origin.lat and coord.lon == self.origin.lon:
            return (0.0, 0.0)
        px, py, pz = geodetic_to_ecef(coord.lat, coord.lon, 0.0)
        dx = px - self._ref_ecef[0]
        dy = py - self._ref_ecef[1]
        dz = pz - self._ref_ecef[2]
        east = -self._sin_lon * dx + self._cos_lon * dy
        north = (
            -self._sin_lat * self._cos_lon * dx
            - self._sin_lat * self._sin_lon * dy
            + self._cos_lat * dz
        )
        return (east, north)

    def to_geo(self, point: Point2D) -> GeoPoint:
        east, north = point
        dx = -self._sin_lon * east - self._sin_lat * self._cos_lon * north
        dy = self._cos_lon * east - self._sin_lat * self._sin_lon * north
        dz = self._cos_lat * north
        lat, lon, _ = ecef_to_geodetic(
            self._ref_ecef[0] + dx,
            self._ref_ecef[1] + dy,
            self._ref_ecef[2] + dz,
        )
        return GeoPoint(lat=lat, lon=lon)


def geo_distance(a: GeoPoint, b: GeoPoint) -> float:
    """Great-circle distance in meters matching QGeoCoordinate::distanceTo."""
    if a.lat == b.lat and a.lon == b.lon:
        return 0.0
    lat1 = a.lat * DEG_TO_RAD
    lat2 = b.lat * DEG_TO_RAD
    d_lat = lat2 - lat1
    d_lon = (b.lon - a.lon) * DEG_TO_RAD
    s_lat = math.sin(d_lat * 0.5)
    s_lon = math.sin(d_lon * 0.5)
    h = s_lat * s_lat + math.cos(lat1) * math.cos(lat2) * s_lon * s_lon
    return 2.0 * EARTH_MEAN_RADIUS * math.asin(min(1.0, math.sqrt(h)))


def geo_azimuth(a: GeoPoint, b: GeoPoint) -> float:
    """Initial bearing in degrees [0, 360) matching QGeoCoordinate::azimuthTo."""
    lat1 = a.lat * DEG_TO_RAD
    lat2 = b.lat * DEG_TO_RAD
    d_lon = (b.lon - a.lon) * DEG_TO_RAD
    y = math.sin(d_lon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(d_lon)
    az = math.atan2(y, x) * RAD_TO_DEG
    if az < 0.0:
        az += 360.0
    return az


def geo_at_distance_and_azimuth(coord: GeoPoint, distance: float, azimuth_deg: float) -> GeoPoint:
    """Destination point at given distance (m) and bearing (deg)."""
    lat1 = coord.lat * DEG_TO_RAD
    lon1 = coord.lon * DEG_TO_RAD
    az = azimuth_deg * DEG_TO_RAD
    dr = distance / EARTH_MEAN_RADIUS
    sin_lat1 = math.sin(lat1)
    cos_lat1 = math.cos(lat1)
    sin_dr = math.sin(dr)
    cos_dr = math.cos(dr)
    lat2 = math.asin(max(-1.0, min(1.0, sin_lat1 * cos_dr + cos_lat1 * sin_dr * math.cos(az))))
    lon2 = lon1 + math.atan2(math.sin(az) * sin_dr * cos_lat1, cos_dr - sin_lat1 * math.sin(lat2))
    return GeoPoint(
        lat=lat2 * RAD_TO_DEG,
        lon=((lon2 * RAD_TO_DEG + 540.0) % 360.0) - 180.0,
    )


def circle_to_geo_ring(center: GeoPoint, radius: float, sides: int = 36) -> list[GeoPoint]:
    """Approximate a geographic circle as a closed GeoPoint ring."""
    return [geo_at_distance_and_azimuth(center, radius, (360.0 * i) / sides) for i in range(sides + 1)]
