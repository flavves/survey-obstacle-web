#include "survey_obstacle_planner/geo.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace survey_obstacle_planner {

namespace {

inline constexpr double kDegToRad = std::numbers::pi / 180.0;
inline constexpr double kRadToDeg = 180.0 / std::numbers::pi;

}  // namespace

std::tuple<double, double, double> geodetic_to_ecef(double lat_deg, double lon_deg, double alt) {
    const double lat = lat_deg * kDegToRad;
    const double lon = lon_deg * kDegToRad;
    const double sin_lat = std::sin(lat);
    const double cos_lat = std::cos(lat);
    const double sin_lon = std::sin(lon);
    const double cos_lon = std::cos(lon);
    const double n_val = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_lat * sin_lat);
    return {
        (n_val + alt) * cos_lat * cos_lon,
        (n_val + alt) * cos_lat * sin_lon,
        (n_val * (1.0 - kWgs84E2) + alt) * sin_lat,
    };
}

std::tuple<double, double, double> ecef_to_geodetic(double x, double y, double z) {
    const double lon = std::atan2(y, x);
    const double p = std::hypot(x, y);
    if (p < 1e-12) {
        const double lat = z >= 0.0 ? (std::numbers::pi * 0.5) : (-std::numbers::pi * 0.5);
        const double alt = std::abs(z) - kWgs84B;
        return {lat * kRadToDeg, lon * kRadToDeg, alt};
    }

    const double ep2 = (kWgs84A * kWgs84A - kWgs84B * kWgs84B) / (kWgs84B * kWgs84B);
    const double theta = std::atan2(z * kWgs84A, p * kWgs84B);
    const double sin_t = std::sin(theta);
    const double cos_t = std::cos(theta);
    double lat = std::atan2(
        z + ep2 * kWgs84B * sin_t * sin_t * sin_t,
        p - kWgs84E2 * kWgs84A * cos_t * cos_t * cos_t);

    for (int i = 0; i < 2; ++i) {
        const double sin_lat = std::sin(lat);
        const double n_val = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_lat * sin_lat);
        lat = std::atan2(z + kWgs84E2 * n_val * sin_lat, p);
    }

    const double sin_lat = std::sin(lat);
    const double cos_lat = std::cos(lat);
    const double n_val = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_lat * sin_lat);
    const double alt = std::abs(cos_lat) > 1e-10
                           ? (p / cos_lat - n_val)
                           : (std::abs(z) / std::abs(sin_lat) - n_val * (1.0 - kWgs84E2));
    return {lat * kRadToDeg, lon * kRadToDeg, alt};
}

LocalProjection::LocalProjection(const GeoPoint& origin) : origin_(origin) {
    const double lat0 = origin.lat * kDegToRad;
    const double lon0 = origin.lon * kDegToRad;
    sin_lat_ = std::sin(lat0);
    cos_lat_ = std::cos(lat0);
    sin_lon_ = std::sin(lon0);
    cos_lon_ = std::cos(lon0);
    std::tie(ref_x_, ref_y_, ref_z_) = geodetic_to_ecef(origin.lat, origin.lon, 0.0);
}

Point2D LocalProjection::to_local(const GeoPoint& coord) const {
    if (coord.lat == origin_.lat && coord.lon == origin_.lon) {
        return {0.0, 0.0};
    }
    const auto [px, py, pz] = geodetic_to_ecef(coord.lat, coord.lon, 0.0);
    const double dx = px - ref_x_;
    const double dy = py - ref_y_;
    const double dz = pz - ref_z_;
    const double east = -sin_lon_ * dx + cos_lon_ * dy;
    const double north = -sin_lat_ * cos_lon_ * dx - sin_lat_ * sin_lon_ * dy + cos_lat_ * dz;
    return {east, north};
}

GeoPoint LocalProjection::to_geo(const Point2D& point) const {
    const double east = point.x;
    const double north = point.y;
    const double dx = -sin_lon_ * east - sin_lat_ * cos_lon_ * north;
    const double dy = cos_lon_ * east - sin_lat_ * sin_lon_ * north;
    const double dz = cos_lat_ * north;
    const auto [lat, lon, alt] = ecef_to_geodetic(ref_x_ + dx, ref_y_ + dy, ref_z_ + dz);
    (void)alt;
    return GeoPoint{lat, lon, std::nullopt};
}

double geo_distance(const GeoPoint& a, const GeoPoint& b) {
    if (a.lat == b.lat && a.lon == b.lon) {
        return 0.0;
    }
    const double lat1 = a.lat * kDegToRad;
    const double lat2 = b.lat * kDegToRad;
    const double d_lat = lat2 - lat1;
    const double d_lon = (b.lon - a.lon) * kDegToRad;
    const double s_lat = std::sin(d_lat * 0.5);
    const double s_lon = std::sin(d_lon * 0.5);
    const double h = s_lat * s_lat + std::cos(lat1) * std::cos(lat2) * s_lon * s_lon;
    return 2.0 * kEarthMeanRadius * std::asin(std::min(1.0, std::sqrt(h)));
}

double geo_azimuth(const GeoPoint& a, const GeoPoint& b) {
    const double lat1 = a.lat * kDegToRad;
    const double lat2 = b.lat * kDegToRad;
    const double d_lon = (b.lon - a.lon) * kDegToRad;
    const double y = std::sin(d_lon) * std::cos(lat2);
    const double x = std::cos(lat1) * std::sin(lat2) - std::sin(lat1) * std::cos(lat2) * std::cos(d_lon);
    double az = std::atan2(y, x) * kRadToDeg;
    if (az < 0.0) {
        az += 360.0;
    }
    return az;
}

GeoPoint geo_at_distance_and_azimuth(const GeoPoint& coord, double distance_m, double azimuth_deg) {
    const double lat1 = coord.lat * kDegToRad;
    const double lon1 = coord.lon * kDegToRad;
    const double az = azimuth_deg * kDegToRad;
    const double dr = distance_m / kEarthMeanRadius;
    const double sin_lat1 = std::sin(lat1);
    const double cos_lat1 = std::cos(lat1);
    const double sin_dr = std::sin(dr);
    const double cos_dr = std::cos(dr);
    const double lat2 = std::asin(std::clamp(sin_lat1 * cos_dr + cos_lat1 * sin_dr * std::cos(az), -1.0, 1.0));
    const double lon2 = lon1 + std::atan2(std::sin(az) * sin_dr * cos_lat1, cos_dr - sin_lat1 * std::sin(lat2));
    double lon_deg = std::fmod(lon2 * kRadToDeg + 540.0, 360.0);
    if (lon_deg < 0.0) {
        lon_deg += 360.0;
    }
    lon_deg -= 180.0;
    return GeoPoint{lat2 * kRadToDeg, lon_deg, std::nullopt};
}

std::vector<GeoPoint> circle_to_geo_ring(const GeoPoint& center, double radius_m, int sides) {
    const int n = std::max(3, sides);
    std::vector<GeoPoint> ring;
    ring.reserve(static_cast<size_t>(n + 1));
    for (int i = 0; i <= n; ++i) {
        ring.push_back(geo_at_distance_and_azimuth(center, radius_m, (360.0 * static_cast<double>(i)) / n));
    }
    return ring;
}

}  // namespace survey_obstacle_planner
