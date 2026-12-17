#pragma once

#include <tuple>
#include <vector>

#include "survey_obstacle_planner/types.hpp"

namespace survey_obstacle_planner {

inline constexpr double kWgs84A = 6378137.0;
inline constexpr double kWgs84F = 1.0 / 298.257223563;
inline constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);
inline constexpr double kWgs84B = kWgs84A * (1.0 - kWgs84F);
inline constexpr double kEarthMeanRadius = 6371007.2;

std::tuple<double, double, double> geodetic_to_ecef(double lat_deg, double lon_deg, double alt = 0.0);
std::tuple<double, double, double> ecef_to_geodetic(double x, double y, double z);

class LocalProjection {
public:
    explicit LocalProjection(const GeoPoint& origin);

    const GeoPoint& origin() const { return origin_; }

    /// Convert WGS84 coordinate to local tangent plane meters `(east, north)`.
    Point2D to_local(const GeoPoint& coord) const;

    /// Convert local tangent plane meters `(east, north)` back to WGS84.
    GeoPoint to_geo(const Point2D& point) const;

private:
    GeoPoint origin_;
    double sin_lat_ = 0.0;
    double cos_lat_ = 1.0;
    double sin_lon_ = 0.0;
    double cos_lon_ = 1.0;
    double ref_x_ = 0.0;
    double ref_y_ = 0.0;
    double ref_z_ = 0.0;
};

/// Great-circle distance in meters matching QGeoCoordinate::distanceTo.
double geo_distance(const GeoPoint& a, const GeoPoint& b);

/// Initial bearing in degrees [0, 360) matching QGeoCoordinate::azimuthTo.
double geo_azimuth(const GeoPoint& a, const GeoPoint& b);

/// Destination point at given distance (m) and bearing (deg).
GeoPoint geo_at_distance_and_azimuth(const GeoPoint& coord, double distance_m, double azimuth_deg);

/// Approximate a geographic circle as a closed GeoPoint ring.
std::vector<GeoPoint> circle_to_geo_ring(const GeoPoint& center, double radius_m, int sides = 36);

}  // namespace survey_obstacle_planner
