//! WGS84 ECEF <-> Local NED tangent plane projection and spherical geodesics.

use std::f64::consts::PI;

use crate::types::{GeoPoint, Point2D};

pub const WGS84_A: f64 = 6_378_137.0;
pub const WGS84_F: f64 = 1.0 / 298.257_223_563;
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
pub const WGS84_B: f64 = WGS84_A * (1.0 - WGS84_F);
pub const EARTH_MEAN_RADIUS: f64 = 6_371_007.2;
const DEG_TO_RAD: f64 = PI / 180.0;
const RAD_TO_DEG: f64 = 180.0 / PI;

pub fn geodetic_to_ecef(lat_deg: f64, lon_deg: f64, alt: f64) -> (f64, f64, f64) {
    let lat = lat_deg * DEG_TO_RAD;
    let lon = lon_deg * DEG_TO_RAD;
    let (sin_lat, cos_lat) = lat.sin_cos();
    let (sin_lon, cos_lon) = lon.sin_cos();
    let n_val = WGS84_A / (1.0 - WGS84_E2 * sin_lat * sin_lat).sqrt();
    (
        (n_val + alt) * cos_lat * cos_lon,
        (n_val + alt) * cos_lat * sin_lon,
        (n_val * (1.0 - WGS84_E2) + alt) * sin_lat,
    )
}

pub fn ecef_to_geodetic(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let lon = y.atan2(x);
    let p = x.hypot(y);
    if p < 1e-12 {
        let lat = if z >= 0.0 { PI * 0.5 } else { -PI * 0.5 };
        let alt = z.abs() - WGS84_B;
        return (lat * RAD_TO_DEG, lon * RAD_TO_DEG, alt);
    }

    let ep2 = (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);
    let theta = (z * WGS84_A).atan2(p * WGS84_B);
    let (sin_t, cos_t) = theta.sin_cos();
    let mut lat = (z + ep2 * WGS84_B * sin_t * sin_t * sin_t)
        .atan2(p - WGS84_E2 * WGS84_A * cos_t * cos_t * cos_t);

    for _ in 0..2 {
        let sin_lat = lat.sin();
        let n_val = WGS84_A / (1.0 - WGS84_E2 * sin_lat * sin_lat).sqrt();
        lat = (z + WGS84_E2 * n_val * sin_lat).atan2(p);
    }

    let (sin_lat, cos_lat) = lat.sin_cos();
    let n_val = WGS84_A / (1.0 - WGS84_E2 * sin_lat * sin_lat).sqrt();
    let alt = if cos_lat.abs() > 1e-10 {
        p / cos_lat - n_val
    } else {
        z.abs() / sin_lat.abs() - n_val * (1.0 - WGS84_E2)
    };
    (lat * RAD_TO_DEG, lon * RAD_TO_DEG, alt)
}

#[derive(Debug, Clone, Copy)]
pub struct LocalProjection {
    origin: GeoPoint,
    sin_lat: f64,
    cos_lat: f64,
    sin_lon: f64,
    cos_lon: f64,
    ref_x: f64,
    ref_y: f64,
    ref_z: f64,
}

impl LocalProjection {
    pub fn new(origin: GeoPoint) -> Self {
        let (sin_lat, cos_lat) = (origin.lat * DEG_TO_RAD).sin_cos();
        let (sin_lon, cos_lon) = (origin.lon * DEG_TO_RAD).sin_cos();
        let (ref_x, ref_y, ref_z) = geodetic_to_ecef(origin.lat, origin.lon, 0.0);
        Self {
            origin,
            sin_lat,
            cos_lat,
            sin_lon,
            cos_lon,
            ref_x,
            ref_y,
            ref_z,
        }
    }

    pub fn origin(&self) -> GeoPoint {
        self.origin
    }

    /// Convert WGS84 coordinate to local tangent plane meters `(east, north)`.
    pub fn to_local(&self, coord: GeoPoint) -> Point2D {
        if coord.lat == self.origin.lat && coord.lon == self.origin.lon {
            return Point2D::new(0.0, 0.0);
        }
        let (px, py, pz) = geodetic_to_ecef(coord.lat, coord.lon, 0.0);
        let dx = px - self.ref_x;
        let dy = py - self.ref_y;
        let dz = pz - self.ref_z;
        let east = -self.sin_lon * dx + self.cos_lon * dy;
        let north =
            -self.sin_lat * self.cos_lon * dx - self.sin_lat * self.sin_lon * dy + self.cos_lat * dz;
        Point2D::new(east, north)
    }

    /// Convert local tangent plane meters `(east, north)` back to WGS84.
    pub fn to_geo(&self, point: Point2D) -> GeoPoint {
        let east = point.x;
        let north = point.y;
        let dx = -self.sin_lon * east - self.sin_lat * self.cos_lon * north;
        let dy = self.cos_lon * east - self.sin_lat * self.sin_lon * north;
        let dz = self.cos_lat * north;
        let (lat, lon, _) = ecef_to_geodetic(self.ref_x + dx, self.ref_y + dy, self.ref_z + dz);
        GeoPoint::new(lat, lon)
    }
}

/// Great-circle distance in meters matching QGeoCoordinate::distanceTo.
pub fn geo_distance(a: GeoPoint, b: GeoPoint) -> f64 {
    if a.lat == b.lat && a.lon == b.lon {
        return 0.0;
    }
    let lat1 = a.lat * DEG_TO_RAD;
    let lat2 = b.lat * DEG_TO_RAD;
    let d_lat = lat2 - lat1;
    let d_lon = (b.lon - a.lon) * DEG_TO_RAD;
    let s_lat = (d_lat * 0.5).sin();
    let s_lon = (d_lon * 0.5).sin();
    let h = s_lat * s_lat + lat1.cos() * lat2.cos() * s_lon * s_lon;
    2.0 * EARTH_MEAN_RADIUS * h.sqrt().min(1.0).asin()
}

/// Initial bearing in degrees `[0, 360)` matching QGeoCoordinate::azimuthTo.
pub fn geo_azimuth(a: GeoPoint, b: GeoPoint) -> f64 {
    let lat1 = a.lat * DEG_TO_RAD;
    let lat2 = b.lat * DEG_TO_RAD;
    let d_lon = (b.lon - a.lon) * DEG_TO_RAD;
    let y = d_lon.sin() * lat2.cos();
    let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * d_lon.cos();
    let mut az = y.atan2(x) * RAD_TO_DEG;
    if az < 0.0 {
        az += 360.0;
    }
    az
}

/// Destination point at given distance (m) and bearing (deg).
pub fn geo_at_distance_and_azimuth(coord: GeoPoint, distance_m: f64, azimuth_deg: f64) -> GeoPoint {
    let lat1 = coord.lat * DEG_TO_RAD;
    let lon1 = coord.lon * DEG_TO_RAD;
    let az = azimuth_deg * DEG_TO_RAD;
    let dr = distance_m / EARTH_MEAN_RADIUS;
    let (sin_lat1, cos_lat1) = lat1.sin_cos();
    let (sin_dr, cos_dr) = dr.sin_cos();
    let lat2 = (sin_lat1 * cos_dr + cos_lat1 * sin_dr * az.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let lon2 = lon1 + (az.sin() * sin_dr * cos_lat1).atan2(cos_dr - sin_lat1 * lat2.sin());
    let lon_deg = (lon2 * RAD_TO_DEG + 540.0).rem_euclid(360.0) - 180.0;
    GeoPoint::new(lat2 * RAD_TO_DEG, lon_deg)
}

/// Approximate a geographic circle as a closed GeoPoint ring.
pub fn circle_to_geo_ring(center: GeoPoint, radius_m: f64, sides: usize) -> Vec<GeoPoint> {
    let n = sides.max(3);
    (0..=n)
        .map(|i| geo_at_distance_and_azimuth(center, radius_m, (360.0 * i as f64) / n as f64))
        .collect()
}
