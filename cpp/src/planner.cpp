#include "survey_obstacle_planner/planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <tuple>
#include <unordered_map>

#include "survey_obstacle_planner/geo.hpp"

namespace survey_obstacle_planner {

namespace {

inline constexpr double kDegToRad = std::numbers::pi / 180.0;
inline constexpr double kRadToDeg = 180.0 / std::numbers::pi;

double pt_dist(const Point2D& a, const Point2D& b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

double pt_dot(const Point2D& a, const Point2D& b) {
    return a.x * b.x + a.y * b.y;
}

double pt_cross(const Point2D& a, const Point2D& b) {
    return a.x * b.y - a.y * b.x;
}

double line_len(const Line2D& l) {
    return pt_dist(l.a, l.b);
}

Point2D line_point_at(const Line2D& l, double t) {
    return {
        l.a.x + (l.b.x - l.a.x) * t,
        l.a.y + (l.b.y - l.a.y) * t,
    };
}

double line_angle_deg(const Line2D& l) {
    const double dx = l.b.x - l.a.x;
    const double dy = l.b.y - l.a.y;
    double deg = std::atan2(-dy, dx) * kRadToDeg;
    if (deg < 0.0) {
        deg += 360.0;
    }
    return deg;
}

double distance_to_segment(const Point2D& pt, const Line2D& line) {
    const Point2D d = line.b - line.a;
    const double len_sq = pt_dot(d, d);
    const double t = len_sq > 0.0 ? std::clamp(pt_dot(pt - line.a, d) / len_sq, 0.0, 1.0) : 0.0;
    return pt_dist(pt, line_point_at(line, t));
}

std::optional<Point2D> segment_intersection(const Line2D& l1, const Line2D& l2) {
    const Point2D r = l1.b - l1.a;
    const Point2D s = l2.b - l2.a;
    const double denom = pt_cross(r, s);
    if (std::abs(denom) < 1e-12) {
        return std::nullopt;
    }
    const Point2D qp = l2.a - l1.a;
    const double t = pt_cross(qp, s) / denom;
    const double u = pt_cross(qp, r) / denom;
    constexpr double kEps = 1e-9;
    if (t >= -kEps && t <= 1.0 + kEps && u >= -kEps && u <= 1.0 + kEps) {
        return line_point_at(l1, std::clamp(t, 0.0, 1.0));
    }
    return std::nullopt;
}

Point2D rotate_point(const Point2D& pt, const Point2D& origin, double angle_deg) {
    const double radians = kDegToRad * -angle_deg;
    const double cos_r = std::cos(radians);
    const double sin_r = std::sin(radians);
    const double dx = pt.x - origin.x;
    const double dy = pt.y - origin.y;
    return {
        dx * cos_r - dy * sin_r + origin.x,
        dx * sin_r + dy * cos_r + origin.y,
    };
}

double clamp_grid_angle_90(double angle) {
    while (angle > 90.0) {
        angle -= 180.0;
    }
    while (angle < -90.0) {
        angle += 180.0;
    }
    return angle;
}

double round_to(double value, int decimals) {
    const double factor = std::pow(10.0, decimals);
    return std::round(value * factor) / factor;
}

// =========================================================================
// Boundary Inset & Per-Corner Shrink / Expand
// =========================================================================

std::vector<Point2D> offset_polygon_vertices(
    const std::vector<Point2D>& local_polygon,
    const std::vector<double>& total_offsets) {
    const size_t n = local_polygon.size();
    const double sign = signed_polygon_area(local_polygon) >= 0.0 ? 1.0 : -1.0;
    std::vector<Point2D> result;
    result.reserve(n);

    for (size_t i = 0; i < n; ++i) {
        const Point2D& prev_pt = local_polygon[(i + n - 1) % n];
        const Point2D& curr_pt = local_polygon[i];
        const Point2D& next_pt = local_polygon[(i + 1) % n];
        const Point2D e_prev = curr_pt - prev_pt;
        const Point2D e_next = next_pt - curr_pt;
        const double l_prev = std::hypot(e_prev.x, e_prev.y);
        const double l_next = std::hypot(e_next.x, e_next.y);
        const double d = i < total_offsets.size() ? total_offsets[i] : 0.0;

        if (std::abs(d) <= 1e-9 || l_prev < 1e-9 || l_next < 1e-9) {
            result.push_back(curr_pt);
            continue;
        }
        const Point2D n_prev{(-e_prev.y / l_prev) * sign, (e_prev.x / l_prev) * sign};
        const Point2D n_next{(-e_next.y / l_next) * sign, (e_next.x / l_next) * sign};
        const double bx = n_prev.x + n_next.x;
        const double by = n_prev.y + n_next.y;
        const double denom = 1.0 + (n_prev.x * n_next.x + n_prev.y * n_next.y);

        double mx = n_prev.x;
        double my = n_prev.y;
        if (denom >= 1e-4) {
            mx = bx / denom;
            my = by / denom;
            const double m_len = std::hypot(mx, my);
            if (m_len > 2.5) {
                mx = (mx / m_len) * 2.5;
                my = (my / m_len) * 2.5;
            }
        }
        result.push_back({curr_pt.x + mx * d, curr_pt.y + my * d});
    }
    return result;
}

struct AdjustedSurveyResult {
    Area2D area;
    std::vector<Point2D> adjusted_vertices;
    bool is_adjusted = false;
};

AdjustedSurveyResult compute_adjusted_survey_area(
    const std::vector<Point2D>& local_polygon,
    double boundary_inset,
    const std::vector<double>& vertex_offsets) {
    const size_t n = local_polygon.size();
    const double inset = std::isfinite(boundary_inset) ? boundary_inset : 0.0;
    std::vector<double> offsets(n, 0.0);
    bool has_per_vertex = false;
    for (size_t i = 0; i < n && i < vertex_offsets.size(); ++i) {
        if (std::isfinite(vertex_offsets[i])) {
            offsets[i] = vertex_offsets[i];
            if (std::abs(offsets[i]) > 1e-6) {
                has_per_vertex = true;
            }
        }
    }

    if (std::abs(inset) <= 1e-6 && !has_per_vertex) {
        return {Area2D::from_polygon(local_polygon), local_polygon, false};
    }

    if (!has_per_vertex) {
        const Area2D base_area = Area2D::from_polygon(local_polygon);
        const Area2D area = inset > 0.0 ? base_area.shrunk(inset, 2.5) : base_area.expanded(-inset, 2.0);
        const std::vector<double> uniform(n, inset);
        return {area, offset_polygon_vertices(local_polygon, uniform), true};
    }

    std::vector<double> total_offsets(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        total_offsets[i] = inset + offsets[i];
    }
    const std::vector<Point2D> adjusted_vertices = offset_polygon_vertices(local_polygon, total_offsets);
    const double signed_orig = signed_polygon_area(local_polygon);
    const double signed_adj = signed_polygon_area(adjusted_vertices);
    if (signed_orig * signed_adj <= 0.0 || std::abs(signed_adj) < 1.0) {
        return {Area2D{}, adjusted_vertices, true};
    }

    // Positive fill rule relative to original survey orientation discards inverted bowtie ears
    const Area2D area = Area2D::from_oriented_ring_positive(adjusted_vertices, signed_orig > 0.0);
    return {area, adjusted_vertices, true};
}

// =========================================================================
// Transect Generation Helpers
// =========================================================================

std::vector<Line2D> intersect_lines_with_polygon(
    const std::vector<Line2D>& line_list,
    const std::vector<Point2D>& closed_poly) {
    std::vector<Line2D> result_lines;
    if (closed_poly.size() < 2) {
        return result_lines;
    }
    const size_t edge_count = closed_poly.size() - 1;
    for (const auto& line : line_list) {
        std::vector<Point2D> intersections;
        for (size_t j = 0; j < edge_count; ++j) {
            const auto hit = segment_intersection(line, {closed_poly[j], closed_poly[j + 1]});
            if (hit.has_value()) {
                bool duplicate = false;
                for (const auto& p : intersections) {
                    if (pt_dist(p, *hit) < 1e-7) {
                        duplicate = true;
                        break;
                    }
                }
                if (!duplicate) {
                    intersections.push_back(*hit);
                }
            }
        }
        if (intersections.size() > 1) {
            Point2D first_pt = intersections[0];
            Point2D second_pt = intersections[1];
            double max_dist = 0.0;
            for (size_t a = 0; a < intersections.size(); ++a) {
                for (size_t b = a + 1; b < intersections.size(); ++b) {
                    const double d = pt_dist(intersections[a], intersections[b]);
                    if (d > max_dist) {
                        first_pt = intersections[a];
                        second_pt = intersections[b];
                        max_dist = d;
                    }
                }
            }
            result_lines.push_back({first_pt, second_pt});
        }
    }
    return result_lines;
}

std::vector<Line2D> adjust_line_direction(const std::vector<Line2D>& line_list) {
    std::vector<Line2D> result;
    result.reserve(line_list.size());
    double first_angle = 0.0;
    for (size_t i = 0; i < line_list.size(); ++i) {
        const double ang = line_angle_deg(line_list[i]);
        if (i == 0) {
            first_angle = ang;
        }
        double diff = std::abs(ang - first_angle);
        if (diff > 180.0) {
            diff = 360.0 - diff;
        }
        if (diff > 1.0) {
            result.push_back({line_list[i].b, line_list[i].a});
        } else {
            result.push_back(line_list[i]);
        }
    }
    return result;
}

void adjust_transects_to_entry(
    std::vector<std::vector<GeoPoint>>& transects,
    EntryLocation entry_point) {
    if (transects.empty()) {
        return;
    }
    const bool reverse_points =
        entry_point == EntryLocation::BottomLeft || entry_point == EntryLocation::BottomRight;
    const bool reverse_transects =
        entry_point == EntryLocation::TopRight || entry_point == EntryLocation::BottomRight;
    if (reverse_points) {
        for (auto& t : transects) {
            std::reverse(t.begin(), t.end());
        }
    }
    if (reverse_transects) {
        std::reverse(transects.begin(), transects.end());
    }
}

void optimize_transects_for_shortest_distance(
    const GeoPoint& distance_coord,
    std::vector<std::vector<GeoPoint>>& transects) {
    if (transects.empty()) {
        return;
    }
    const std::array<double, 4> dists = {
        geo_distance(transects.front().front(), distance_coord),
        geo_distance(transects.front().back(), distance_coord),
        geo_distance(transects.back().front(), distance_coord),
        geo_distance(transects.back().back(), distance_coord),
    };
    int shortest_idx = 0;
    for (int k = 1; k < 4; ++k) {
        if (dists[static_cast<size_t>(k)] < dists[static_cast<size_t>(shortest_idx)]) {
            shortest_idx = k;
        }
    }
    if (shortest_idx > 1) {
        std::reverse(transects.begin(), transects.end());
    }
    if (shortest_idx & 1) {
        for (auto& t : transects) {
            std::reverse(t.begin(), t.end());
        }
    }
}

Area2D build_exclusion_areas(
    const std::vector<Obstacle>& obstacles,
    const LocalProjection& proj,
    double grid_angle_deg,
    double clearance) {
    std::vector<Area2D> geoms;
    const double expand_dist = std::max(0.0, clearance) + kRoutingTolerance;

    for (const auto& obs : obstacles) {
        if (obstacle_is_inclusion(obs)) {
            continue;
        }
        if (const auto* poly_obs = std::get_if<PolygonObstacle>(&obs)) {
            if (poly_obs->vertices.size() < 3) {
                continue;
            }
            std::vector<Point2D> local_poly;
            local_poly.reserve(poly_obs->vertices.size());
            for (const auto& c : poly_obs->vertices) {
                local_poly.push_back(proj.to_local(c));
            }
            const Area2D poly_area = Area2D::from_polygon(local_poly);
            if (!poly_area.is_empty()) {
                geoms.push_back(poly_area.expanded(expand_dist, 2.0));
            }
        } else if (const auto* circ_obs = std::get_if<CircleObstacle>(&obs)) {
            if (!std::isfinite(circ_obs->center.lat) || !std::isfinite(circ_obs->center.lon) ||
                !std::isfinite(circ_obs->radius) || circ_obs->radius <= 0.0) {
                continue;
            }
            const double expanded_radius =
                (circ_obs->radius + expand_dist) / std::cos(std::numbers::pi / kCircleSides);
            const double rotation =
                std::numbers::pi / kCircleSides - (grid_angle_deg * std::numbers::pi) / 180.0;
            const Point2D center_local = proj.to_local(circ_obs->center);
            std::vector<Point2D> octagon;
            octagon.reserve(kCircleSides);
            for (int v = 0; v < kCircleSides; ++v) {
                const double theta = rotation + 2.0 * std::numbers::pi * static_cast<double>(v) / kCircleSides;
                octagon.push_back({
                    center_local.x + std::cos(theta) * expanded_radius,
                    center_local.y + std::sin(theta) * expanded_radius,
                });
            }
            const Area2D oct_area = Area2D::from_polygon(octagon);
            if (!oct_area.is_empty()) {
                geoms.push_back(oct_area);
            }
        }
    }

    return Area2D::union_all(geoms);
}

std::vector<std::vector<TransectPoint>> build_single_polygon_transects(
    const std::vector<Point2D>& polygon_points,
    const SurveyOptions& options,
    const LocalProjection& proj,
    bool refly,
    const std::vector<std::vector<TransectPoint>>& existing_transects,
    const std::optional<GeoPoint>& start_target_coord) {
    if (polygon_points.size() < 3) {
        return {};
    }
    std::vector<Point2D> closed_poly = polygon_points;
    closed_poly.push_back(polygon_points.front());

    double min_x = polygon_points[0].x;
    double max_x = polygon_points[0].x;
    double min_y = polygon_points[0].y;
    double max_y = polygon_points[0].y;
    for (const auto& p : polygon_points) {
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    }
    const Point2D bounding_center{(min_x + max_x) * 0.5, (min_y + max_y) * 0.5};
    const double diagonal = std::hypot(max_x - min_x, max_y - min_y);
    const double max_width = diagonal * 1.5;
    if (max_width <= 0.0) {
        return {};
    }

    const double grid_angle = clamp_grid_angle_90(options.grid_angle) + (refly ? 90.0 : 0.0);
    double grid_spacing = options.spacing;
    std::vector<Line2D> line_list;

    const double half_w = max_width * 0.5;
    if (!std::isfinite(grid_spacing) || grid_spacing <= 0.0) {
        line_list.push_back({
            rotate_point({bounding_center.x, bounding_center.y - half_w}, bounding_center, grid_angle),
            rotate_point({bounding_center.x, bounding_center.y + half_w}, bounding_center, grid_angle),
        });
    } else {
        grid_spacing = std::max(grid_spacing, diagonal / static_cast<double>(kMaxTransectCount));
        double transect_x = bounding_center.x - half_w;
        const double transect_x_max = transect_x + max_width;
        while (transect_x < transect_x_max) {
            line_list.push_back({
                rotate_point({transect_x, bounding_center.y - half_w}, bounding_center, grid_angle),
                rotate_point({transect_x, bounding_center.y + half_w}, bounding_center, grid_angle),
            });
            transect_x += grid_spacing;
        }
    }

    std::vector<Line2D> intersect_lines = intersect_lines_with_polygon(line_list, closed_poly);
    if (intersect_lines.size() < 2 && !line_list.empty()) {
        const Line2D& first_line = line_list[0];
        const Point2D line_center = line_point_at(first_line, 0.5);
        const Point2D offset = bounding_center - line_center;
        const Line2D center_line{first_line.a + offset, first_line.b + offset};
        intersect_lines = intersect_lines_with_polygon({center_line}, closed_poly);
    }

    const std::vector<Line2D> result_lines = adjust_line_direction(intersect_lines);
    std::vector<std::vector<GeoPoint>> transects;
    transects.reserve(result_lines.size());
    for (const auto& l : result_lines) {
        transects.push_back({proj.to_geo(l.a), proj.to_geo(l.b)});
    }

    if (!refly && start_target_coord.has_value()) {
        optimize_transects_for_shortest_distance(*start_target_coord, transects);
    } else {
        adjust_transects_to_entry(transects, options.entry_point);
    }

    if (refly && !existing_transects.empty() && !existing_transects.back().empty()) {
        optimize_transects_for_shortest_distance(existing_transects.back().back().coord, transects);
    }

    if (options.fly_alternate_transects) {
        std::vector<std::vector<GeoPoint>> alt;
        alt.reserve(transects.size());
        for (size_t i = 0; i < transects.size(); i += 2) {
            alt.push_back(transects[i]);
        }
        for (int i = static_cast<int>(transects.size()) - 1; i > 0; --i) {
            if (i & 1) {
                alt.push_back(transects[static_cast<size_t>(i)]);
            }
        }
        transects = std::move(alt);
    }

    // Lawnmower alternation
    bool reverse_vertices = false;
    for (auto& t : transects) {
        if (reverse_vertices) {
            std::reverse(t.begin(), t.end());
        }
        reverse_vertices = !reverse_vertices;
    }

    const double turnaround = std::max(0.0, options.turnaround_distance);
    const double trigger_dist = std::max(0.0, options.trigger_distance);
    std::vector<std::vector<TransectPoint>> built;
    built.reserve(transects.size());

    for (const auto& t : transects) {
        if (t.size() < 2) {
            continue;
        }
        const GeoPoint& entry = t[0];
        const GeoPoint& exit_pt = t[1];
        std::vector<TransectPoint> item;
        if (turnaround > 0.0) {
            const double az = geo_azimuth(entry, exit_pt);
            item.push_back({geo_at_distance_and_azimuth(entry, -turnaround, az), CoordType::Turnaround});
        }
        item.push_back({entry, CoordType::SurveyEntry});
        if (options.hover_and_capture && trigger_dist > 0.0) {
            const double seg_len = geo_distance(entry, exit_pt);
            const double az = geo_azimuth(entry, exit_pt);
            for (double d = trigger_dist; d < seg_len; d += trigger_dist) {
                item.push_back({geo_at_distance_and_azimuth(entry, d, az), CoordType::InteriorHoverTrigger});
            }
        }
        item.push_back({exit_pt, CoordType::SurveyExit});
        if (turnaround > 0.0) {
            const double az = geo_azimuth(exit_pt, entry);
            item.push_back({geo_at_distance_and_azimuth(exit_pt, -turnaround, az), CoordType::Turnaround});
        }
        built.push_back(std::move(item));
    }
    return built;
}

std::optional<GeoPoint> find_coord_by_type(
    const std::vector<TransectPoint>& transect,
    CoordType target) {
    for (const auto& tp : transect) {
        if (tp.coord_type == target) {
            return tp.coord;
        }
    }
    return std::nullopt;
}

PlanResult plan_survey_single(
    const std::vector<GeoPoint>& raw_poly,
    const std::vector<Obstacle>& obs_list,
    const SurveyOptions& opts) {
    if (raw_poly.size() < 3) {
        PlanResult err;
        err.ok = false;
        err.error_code = "minVertices";
        err.error = "Survey polygon must contain at least 3 vertices.";
        return err;
    }

    const GeoPoint& origin = raw_poly[0];
    const LocalProjection proj(origin);
    std::vector<Point2D> local_raw_poly;
    local_raw_poly.reserve(raw_poly.size());
    for (const auto& c : raw_poly) {
        local_raw_poly.push_back(proj.to_local(c));
    }
    const double raw_survey_area_sqm = Area2D::from_polygon(local_raw_poly).total_area_sq_meters();

    const AdjustedSurveyResult adjusted =
        compute_adjusted_survey_area(local_raw_poly, opts.boundary_inset, opts.vertex_offsets);

    const auto outer_rings_local = adjusted.area.outer_rings();
    std::vector<std::vector<GeoPoint>> effective_survey_rings;
    effective_survey_rings.reserve(outer_rings_local.size());
    for (const auto& ring : outer_rings_local) {
        std::vector<GeoPoint> geo_ring;
        geo_ring.reserve(ring.size());
        for (const auto& pt : ring) {
            geo_ring.push_back(proj.to_geo(pt));
        }
        effective_survey_rings.push_back(std::move(geo_ring));
    }

    std::vector<GeoPoint> adjusted_vertices_geo;
    adjusted_vertices_geo.reserve(adjusted.adjusted_vertices.size());
    for (const auto& pt : adjusted.adjusted_vertices) {
        adjusted_vertices_geo.push_back(proj.to_geo(pt));
    }

    std::optional<int> valid_start_idx = std::nullopt;
    if (opts.start_vertex_index.has_value() && *opts.start_vertex_index >= 0 &&
        *opts.start_vertex_index < static_cast<int>(raw_poly.size())) {
        valid_start_idx = opts.start_vertex_index;
    }

    if (adjusted.area.is_empty() || effective_survey_rings.empty()) {
        PlanResult err;
        err.ok = false;
        err.error_code = "insetCollapsed";
        err.error = "Boundary inset collapsed the survey area to zero.";
        err.adjusted_vertices = std::move(adjusted_vertices_geo);
        err.boundary_adjusted = adjusted.is_adjusted;
        err.start_vertex_index = valid_start_idx;
        return err;
    }

    const std::vector<Point2D>* effective_local_poly = &local_raw_poly;
    if (adjusted.is_adjusted && !outer_rings_local.empty()) {
        size_t best_idx = 0;
        double best_area = std::abs(signed_polygon_area(outer_rings_local[0]));
        for (size_t i = 1; i < outer_rings_local.size(); ++i) {
            const double a = std::abs(signed_polygon_area(outer_rings_local[i]));
            if (a > best_area) {
                best_area = a;
                best_idx = i;
            }
        }
        effective_local_poly = &outer_rings_local[best_idx];
    }

    std::optional<GeoPoint> start_target_coord = std::nullopt;
    if (valid_start_idx.has_value()) {
        const size_t idx = static_cast<size_t>(*valid_start_idx);
        start_target_coord = adjusted.is_adjusted ? adjusted_vertices_geo[idx] : raw_poly[idx];
    }

    // Phase 1: Base grid transects (+ optional 90-degree refly)
    auto transects = build_single_polygon_transects(
        *effective_local_poly, opts, proj, false, {}, start_target_coord);
    if (opts.refly_90_degrees && !transects.empty()) {
        auto refly_transects = build_single_polygon_transects(
            *effective_local_poly, opts, proj, true, transects, std::nullopt);
        transects.insert(transects.end(), refly_transects.begin(), refly_transects.end());
    }

    std::vector<Obstacle> active_exclusions;
    for (const auto& o : obs_list) {
        if (!obstacle_is_inclusion(o)) {
            active_exclusions.push_back(o);
        }
    }

    const double turnaround = std::max(0.0, opts.turnaround_distance);
    const Area2D flight_area = adjusted.area.expanded(turnaround, 2.0);
    const Area2D obstacle_area = active_exclusions.empty()
                                     ? Area2D{}
                                     : build_exclusion_areas(active_exclusions, proj, opts.grid_angle, opts.clearance);

    std::vector<std::vector<GeoPoint>> expanded_obstacle_rings;
    for (const auto& ring : obstacle_area.rings()) {
        std::vector<GeoPoint> geo_ring;
        geo_ring.reserve(ring.size());
        for (const auto& pt : ring) {
            geo_ring.push_back(proj.to_geo(pt));
        }
        expanded_obstacle_rings.push_back(std::move(geo_ring));
    }

    bool obstacle_avoidance_active = false;
    std::string obstacle_error;
    std::string obstacle_error_code;
    double transition_distance = 0.0;
    std::optional<double> unoptimized_distance = std::nullopt;

    // Phase 2: Clip transects & connect segments via Visibility Graph + Dijkstra + bounded 2-opt
    if (!transects.empty() && !obstacle_area.is_empty() && obstacle_area.intersects(flight_area)) {
        obstacle_avoidance_active = true;
        const Area2D coverage_area = adjusted.area.subtracted(obstacle_area);
        const Area2D routing_area = flight_area.subtracted(obstacle_area);
        const SurveyPathPlanner coverage_planner(coverage_area);
        SurveyPathPlanner routing_planner(routing_area);

        std::vector<CoverageSegment> segments;
        for (const auto& transect : transects) {
            const auto entry = find_coord_by_type(transect, CoordType::SurveyEntry);
            const auto exit_pt = find_coord_by_type(transect, CoordType::SurveyExit);
            if (!entry.has_value() || !exit_pt.has_value()) {
                continue;
            }
            const auto clipped = coverage_planner.clip({proj.to_local(*entry), proj.to_local(*exit_pt)});
            for (const auto& coverage : clipped) {
                Line2D flight = coverage;
                if (turnaround > 0.0) {
                    const double cov_len = line_len(coverage);
                    if (cov_len > kGeometryTolerance) {
                        const Point2D ext = (coverage.b - coverage.a) * (turnaround / cov_len);
                        const auto before = routing_planner.clip({coverage.a - ext, coverage.a});
                        if (!before.empty() && pt_dist(before.back().b, coverage.a) < kGeometryTolerance) {
                            flight.a = before.back().a;
                        }
                        const auto after = routing_planner.clip({coverage.b, coverage.b + ext});
                        if (!after.empty() && pt_dist(after.front().a, coverage.b) < kGeometryTolerance) {
                            flight.b = after.front().b;
                        }
                    }
                }
                segments.push_back({coverage, flight});
                if (static_cast<int>(segments.size()) > kMaxTransectCount) {
                    obstacle_error_code = "tooManySegments";
                    obstacle_error = "Obstacle clipping generated too many transect segments.";
                    transects.clear();
                    break;
                }
            }
            if (!obstacle_error.empty()) {
                break;
            }
        }

        if (obstacle_error.empty()) {
            // A pinned start corner keeps the start, so it switches free endpoints off.
            std::optional<SurveyPathPlanner::FreeEnds> free_ends = std::nullopt;
            if (opts.free_endpoints && !valid_start_idx.has_value()) {
                free_ends.emplace();
                if (opts.home_position.has_value()) {
                    const Point2D home_local = proj.to_local(*opts.home_position);
                    if (opts.route_approach) {
                        free_ends->from = home_local;
                    }
                    if (opts.route_return) {
                        free_ends->to = home_local;
                    }
                }
            }
            if (!opts.fly_alternate_transects && opts.optimize_order && segments.size() >= (free_ends ? 2u : 4u)) {
                double raw_dist = 0.0;
                std::optional<Point2D> prev_end = std::nullopt;
                bool raw_valid = true;
                for (const auto& seg : segments) {
                    if (prev_end.has_value()) {
                        const auto p = routing_planner.shortest_path(*prev_end, seg.flight.a);
                        if (p.empty()) {
                            raw_valid = false;
                            break;
                        }
                        for (size_t k = 1; k < p.size(); ++k) {
                            raw_dist += pt_dist(p[k - 1], p[k]);
                        }
                    }
                    raw_dist += line_len(seg.flight);
                    prev_end = seg.flight.b;
                }
                if (raw_valid) {
                    unoptimized_distance = raw_dist;
                }
                segments = routing_planner.optimize_order(segments, free_ends);
            }

            std::vector<std::vector<TransectPoint>> planned;
            std::optional<Point2D> current = std::nullopt;
            const double trigger_dist = std::max(0.0, opts.trigger_distance);

            for (const auto& seg : segments) {
                if (!planned.empty() && current.has_value()) {
                    const auto path = routing_planner.shortest_path(*current, seg.flight.a);
                    if (path.empty()) {
                        obstacle_error_code = "noSafePath";
                        obstacle_error = "No safe path found around obstacles inside the survey area.";
                        transects.clear();
                        break;
                    }
                    for (size_t i = 1; i + 1 < path.size(); ++i) {
                        planned.back().push_back({proj.to_geo(path[i]), CoordType::Interior});
                    }
                }

                std::vector<TransectPoint> t_item;
                if (turnaround > 0.0) {
                    t_item.push_back({proj.to_geo(seg.flight.a), CoordType::Turnaround});
                }
                const GeoPoint entry_geo = proj.to_geo(seg.coverage.a);
                const GeoPoint exit_geo = proj.to_geo(seg.coverage.b);
                t_item.push_back({entry_geo, CoordType::SurveyEntry});
                if (opts.hover_and_capture && trigger_dist > 0.0) {
                    const double seg_len = geo_distance(entry_geo, exit_geo);
                    const double az = geo_azimuth(entry_geo, exit_geo);
                    for (double d = trigger_dist; d < seg_len; d += trigger_dist) {
                        t_item.push_back({geo_at_distance_and_azimuth(entry_geo, d, az),
                                          CoordType::InteriorHoverTrigger});
                    }
                }
                t_item.push_back({exit_geo, CoordType::SurveyExit});
                if (turnaround > 0.0) {
                    t_item.push_back({proj.to_geo(seg.flight.b), CoordType::Turnaround});
                }
                planned.push_back(std::move(t_item));
                current = seg.flight.b;
            }

            if (obstacle_error.empty()) {
                if (planned.empty()) {
                    obstacle_error_code = "noAreaLeft";
                    obstacle_error = "No traversable survey area remains after applying obstacles.";
                }
                transects = std::move(planned);
            }
        }
    }

    // Phase 3: Approach & Departure (RTL) obstacle transitions
    std::vector<GeoPoint> approach_points;
    std::vector<GeoPoint> departure_points;
    if (obstacle_error.empty() && !transects.empty() && opts.home_position.has_value() &&
        (opts.route_approach || opts.route_return)) {
        const GeoPoint survey_entry = transects.front().front().coord;
        const GeoPoint survey_exit = transects.back().back().coord;
        const GeoPoint home = *opts.home_position;

        if (!obstacle_area.is_empty()) {
            const Bounds2D ob = obstacle_area.bounding_rect();
            double min_x = ob.min_x;
            double min_y = ob.min_y;
            double max_x = ob.max_x;
            double max_y = ob.max_y;
            for (const auto& coord : {home, survey_entry, survey_exit}) {
                const Point2D lp = proj.to_local(coord);
                min_x = std::min(min_x, lp.x);
                max_x = std::max(max_x, lp.x);
                min_y = std::min(min_y, lp.y);
                max_y = std::max(max_y, lp.y);
            }
            const double margin = std::max(0.0, opts.clearance) + kRoutingTolerance;
            const Area2D trans_area =
                Area2D::from_rect(min_x - margin, min_y - margin, max_x + margin, max_y + margin)
                    .subtracted(obstacle_area);
            SurveyPathPlanner trans_planner(trans_area);

            const auto approach = opts.route_approach
                                      ? trans_planner.shortest_path(proj.to_local(home), proj.to_local(survey_entry))
                                      : std::vector<Point2D>{};
            const auto departure = opts.route_return
                                       ? trans_planner.shortest_path(proj.to_local(survey_exit), proj.to_local(home))
                                       : std::vector<Point2D>{};

            if ((opts.route_approach && approach.empty()) || (opts.route_return && departure.empty())) {
                obstacle_error_code = "noTransitionPath";
                obstacle_error = "No safe approach or return path around obstacles from Home.";
                transects.clear();
            } else {
                if (approach.size() > 2) {
                    obstacle_avoidance_active = true;
                    for (int i = static_cast<int>(approach.size()) - 2; i >= 1; --i) {
                        const GeoPoint coord = proj.to_geo(approach[static_cast<size_t>(i)]);
                        transition_distance += geo_distance(coord, transects.front().front().coord);
                        transects.front().insert(transects.front().begin(), {coord, CoordType::Interior});
                    }
                }
                if (approach.size() >= 2) {
                    approach_points.reserve(approach.size());
                    for (const auto& p : approach) {
                        approach_points.push_back(proj.to_geo(p));
                    }
                }
                if (departure.size() > 2) {
                    obstacle_avoidance_active = true;
                    for (size_t i = 1; i < departure.size(); ++i) {
                        const GeoPoint coord = proj.to_geo(departure[i]);
                        transition_distance += geo_distance(coord, transects.back().back().coord);
                        transects.back().push_back({coord, CoordType::Interior});
                    }
                }
                if (departure.size() >= 2) {
                    departure_points.reserve(departure.size());
                    for (const auto& p : departure) {
                        departure_points.push_back(proj.to_geo(p));
                    }
                }
            }
        } else {
            if (opts.route_approach) {
                approach_points = {home, survey_entry};
            }
            if (opts.route_return) {
                departure_points = {survey_exit, home};
            }
        }
    }

    if (!obstacle_error.empty()) {
        PlanResult err;
        err.ok = false;
        err.error = obstacle_error;
        err.error_code = obstacle_error_code;
        err.obstacle_avoidance_active = obstacle_avoidance_active;
        err.expanded_obstacle_rings = std::move(expanded_obstacle_rings);
        err.effective_survey_rings = std::move(effective_survey_rings);
        err.adjusted_vertices = std::move(adjusted_vertices_geo);
        err.boundary_adjusted = adjusted.is_adjusted;
        err.start_vertex_index = valid_start_idx;
        return err;
    }

    // Flatten into ordered waypoints & coverage/transit segments
    std::vector<PlannedWaypoint> waypoints;
    std::vector<std::pair<GeoPoint, GeoPoint>> coverage_segments;
    std::vector<std::pair<GeoPoint, GeoPoint>> transit_segments;
    double total_distance = 0.0;
    double coverage_distance = 0.0;
    double transit_distance = 0.0;
    int capture_stops = 0;
    int seq = 1;

    for (size_t t_idx = 0; t_idx < transects.size(); ++t_idx) {
        bool in_coverage = false;
        for (const auto& tp : transects[t_idx]) {
            if (!waypoints.empty()) {
                const PlannedWaypoint& prev = waypoints.back();
                const double seg_dist = geo_distance(prev.coord, tp.coord);
                if (seg_dist < 1e-4 && prev.coord_type == tp.coord_type) {
                    continue;
                }
                total_distance += seg_dist;
                if (in_coverage &&
                    (tp.coord_type == CoordType::SurveyExit ||
                     tp.coord_type == CoordType::InteriorHoverTrigger)) {
                    coverage_distance += seg_dist;
                    coverage_segments.emplace_back(prev.coord, tp.coord);
                } else {
                    transit_distance += seg_dist;
                    transit_segments.emplace_back(prev.coord, tp.coord);
                }
            }

            if (tp.coord_type == CoordType::SurveyEntry) {
                in_coverage = true;
                ++capture_stops;
            } else if (tp.coord_type == CoordType::InteriorHoverTrigger) {
                ++capture_stops;
            } else if (tp.coord_type == CoordType::SurveyExit) {
                in_coverage = false;
                ++capture_stops;
            }

            waypoints.push_back({
                seq++,
                tp.coord,
                tp.coord_type,
                static_cast<int>(t_idx),
                opts.altitude,
            });
        }
    }

    const double trigger_dist = std::max(0.0, opts.trigger_distance);
    int camera_shots = 0;
    if (trigger_dist > 0.0) {
        if (opts.hover_and_capture) {
            camera_shots = capture_stops;
        } else {
            for (const auto& t : transects) {
                const auto entry = find_coord_by_type(t, CoordType::SurveyEntry);
                const auto exit_pt = find_coord_by_type(t, CoordType::SurveyExit);
                if (entry.has_value() && exit_pt.has_value()) {
                    camera_shots += static_cast<int>(std::ceil(geo_distance(*entry, *exit_pt) / trigger_dist));
                }
            }
        }
    }

    // Include outer Home -> first WP and last WP -> Home legs for exact parity with build_simulation_track()
    double home_approach_extra = 0.0;
    double home_return_extra = 0.0;
    if (opts.home_position.has_value() && !waypoints.empty()) {
        const GeoPoint& home_pt = *opts.home_position;
        if (opts.route_approach) {
            const double d_start = geo_distance(home_pt, waypoints.front().coord);
            if (d_start > 0.05) {
                home_approach_extra = d_start;
            }
        }
        if (opts.route_return) {
            const double d_end = geo_distance(waypoints.back().coord, home_pt);
            if (d_end > 0.05) {
                home_return_extra = d_end;
            }
        }
    }

    const double home_transition_extra = home_approach_extra + home_return_extra;
    total_distance += home_transition_extra;
    transit_distance += home_transition_extra;
    transition_distance += home_transition_extra;

    const double hover_delay_seconds = opts.hover_and_capture ? static_cast<double>(capture_stops) : 0.0;
    const double speed = std::max(0.5, opts.speed > 0.0 ? opts.speed : 5.0);
    const double estimated_time_seconds = total_distance / speed + hover_delay_seconds;
    const double survey_area_sqm = adjusted.area.total_area_sq_meters();
    const double effective_area_sqm =
        obstacle_area.is_empty() ? survey_area_sqm : adjusted.area.subtracted(obstacle_area).total_area_sq_meters();

    double saved_by_2opt = 0.0;
    if (unoptimized_distance.has_value() && *unoptimized_distance > (total_distance - transition_distance) + 0.1) {
        saved_by_2opt = *unoptimized_distance - (total_distance - transition_distance);
    }
    const double saved_pct = (unoptimized_distance.has_value() && *unoptimized_distance > 0.0 && saved_by_2opt > 0.0)
                                 ? (saved_by_2opt / *unoptimized_distance) * 100.0
                                 : 0.0;

    PlanStats stats;
    stats.transect_count = static_cast<int>(transects.size());
    stats.waypoint_count = static_cast<int>(waypoints.size());
    stats.total_distance = total_distance;
    stats.coverage_distance = coverage_distance;
    stats.transit_distance = transit_distance;
    stats.transition_distance = transition_distance;
    stats.raw_survey_area_sqm = raw_survey_area_sqm;
    stats.survey_area_sqm = survey_area_sqm;
    stats.effective_area_sqm = effective_area_sqm;
    stats.camera_shots = camera_shots;
    stats.hover_delay_seconds = hover_delay_seconds;
    stats.estimated_time_seconds = estimated_time_seconds;
    stats.unoptimized_distance = unoptimized_distance;
    stats.saved_by_2opt = saved_by_2opt;
    stats.saved_by_2opt_percent = saved_pct;

    PlanResult out;
    out.ok = true;
    out.obstacle_avoidance_active = obstacle_avoidance_active;
    out.transects = std::move(transects);
    out.waypoints = std::move(waypoints);
    out.coverage_segments = std::move(coverage_segments);
    out.transit_segments = std::move(transit_segments);
    out.approach_points = std::move(approach_points);
    out.departure_points = std::move(departure_points);
    out.expanded_obstacle_rings = std::move(expanded_obstacle_rings);
    out.effective_survey_rings = std::move(effective_survey_rings);
    out.adjusted_vertices = std::move(adjusted_vertices_geo);
    out.boundary_adjusted = adjusted.is_adjusted;
    out.start_vertex_index = valid_start_idx;
    out.stats = stats;
    return out;
}

int normalize_optimal_angle(double angle) {
    int a = static_cast<int>(std::llround(angle));
    while (a > 90) {
        a -= 180;
    }
    while (a <= -90) {
        a += 180;
    }
    return a == 0 ? 0 : a;
}

double circular_angle_diff_deg(double a, double b) {
    const int d = std::abs(normalize_optimal_angle(a) - normalize_optimal_angle(b));
    return d > 90 ? static_cast<double>(180 - d) : static_cast<double>(d);
}

std::vector<int> collect_geometry_edge_angles(
    const std::vector<GeoPoint>& survey_polygon,
    const std::vector<Obstacle>& obstacles) {
    std::vector<int> angles;
    if (survey_polygon.size() < 3) {
        return angles;
    }
    const LocalProjection proj(survey_polygon[0]);

    auto add_ring = [&](const std::vector<GeoPoint>& ring) {
        if (ring.size() < 2) {
            return;
        }
        std::vector<Point2D> local;
        local.reserve(ring.size());
        for (const auto& c : ring) {
            local.push_back(proj.to_local(c));
        }
        const size_t n = local.size();
        for (size_t i = 0; i < n; ++i) {
            const Point2D& p1 = local[i];
            const Point2D& p2 = local[(i + 1) % n];
            const double dx = p2.x - p1.x;
            const double dy = p2.y - p1.y;
            if (std::hypot(dx, dy) > 1e-3) {
                const int parallel = normalize_optimal_angle(std::atan2(dx, dy) * kRadToDeg);
                const int perp = normalize_optimal_angle(static_cast<double>(parallel + 90));
                angles.push_back(parallel);
                angles.push_back(perp);
            }
        }
    };

    add_ring(survey_polygon);
    for (const auto& obs : obstacles) {
        if (!obstacle_is_inclusion(obs)) {
            if (const auto* poly_obs = std::get_if<PolygonObstacle>(&obs)) {
                if (poly_obs->vertices.size() >= 3) {
                    add_ring(poly_obs->vertices);
                }
            }
        }
    }
    return angles;
}

struct CandidateRecord {
    int angle = 0;
    EntryLocation entry = EntryLocation::TopLeft;
    SurveyOptions opts;
    PlanResult result;
};

using CandidateKey = std::tuple<double, double, int, int>;

CandidateKey candidate_sort_key(const CandidateRecord& rec) {
    const PlanStats& s = *rec.result.stats;
    return {
        round_to(s.total_distance, 4),
        round_to(s.transit_distance, 4),
        s.waypoint_count,
        std::abs(rec.angle),
    };
}

double compute_min_coverage_threshold(
    const std::vector<const CandidateRecord*>& candidates,
    const SurveyOptions& opts,
    double min_coverage_ratio) {
    if (candidates.empty()) {
        return 0.0;
    }
    const double ratio = std::clamp(min_coverage_ratio, 0.0, 1.0);
    if (ratio <= 0.0) {
        return 0.0;
    }
    double peak_cov = 0.0;
    for (const auto* rec : candidates) {
        if (rec->result.stats.has_value()) {
            peak_cov = std::max(peak_cov, rec->result.stats->coverage_distance);
        }
    }
    if (peak_cov <= 0.0) {
        return 0.0;
    }
    const double eff_area =
        candidates[0]->result.stats.has_value() ? candidates[0]->result.stats->effective_area_sqm : 0.0;
    const double spacing = std::max(1e-3, opts.spacing > 0.0 ? opts.spacing : 20.0);
    const double refly_factor = opts.refly_90_degrees ? 2.0 : 1.0;
    const double expected_cov = eff_area > 0.0 ? (eff_area / spacing) * refly_factor : peak_cov;
    const double ref_cov = std::min(peak_cov, expected_cov > 0.0 ? expected_cov : peak_cov);
    return ref_cov * ratio - 1e-6;
}

std::vector<const CandidateRecord*> select_coverage_qualified(
    const std::vector<const CandidateRecord*>& candidates,
    const SurveyOptions& opts,
    double min_coverage_ratio) {
    if (candidates.empty()) {
        return {};
    }
    const double min_cov = compute_min_coverage_threshold(candidates, opts, min_coverage_ratio);
    if (min_cov <= 0.0) {
        return candidates;
    }
    std::vector<const CandidateRecord*> qualified;
    for (const auto* rec : candidates) {
        if (rec->result.stats.has_value() && rec->result.stats->coverage_distance >= min_cov) {
            qualified.push_back(rec);
        }
    }
    return qualified.empty() ? candidates : qualified;
}

double polyline_geo_dist(const std::vector<GeoPoint>& coords) {
    double total = 0.0;
    for (size_t i = 1; i < coords.size(); ++i) {
        total += geo_distance(coords[i - 1], coords[i]);
    }
    return total;
}

struct SwapObstacleContext {
    LocalProjection proj;
    SurveyPathPlanner planner;
};

std::optional<SwapObstacleContext> build_swap_obstacle_planner(
    const std::vector<GeoPoint>& survey_polygon,
    const std::vector<Obstacle>& obstacles,
    const GeoPoint& home_coord,
    const std::vector<GeoPoint>& extra_coords,
    double clearance) {
    std::vector<Obstacle> valid_obs;
    for (const auto& o : obstacles) {
        if (!obstacle_is_inclusion(o)) {
            valid_obs.push_back(o);
        }
    }
    if (valid_obs.empty() || survey_polygon.size() < 3) {
        return std::nullopt;
    }

    LocalProjection proj(survey_polygon[0]);
    const double margin = std::max(0.0, clearance) + kRoutingTolerance;
    std::vector<Area2D> expanded;

    for (const auto& obs : valid_obs) {
        if (const auto* poly_obs = std::get_if<PolygonObstacle>(&obs)) {
            if (poly_obs->vertices.size() >= 3) {
                std::vector<Point2D> pts;
                pts.reserve(poly_obs->vertices.size());
                for (const auto& c : poly_obs->vertices) {
                    pts.push_back(proj.to_local(c));
                }
                const Area2D poly = Area2D::from_polygon(pts);
                if (!poly.is_empty()) {
                    expanded.push_back(poly.expanded(margin, 10.0));
                }
            }
        } else if (const auto* circ_obs = std::get_if<CircleObstacle>(&obs)) {
            if (circ_obs->radius > 0.0) {
                const Point2D c_loc = proj.to_local(circ_obs->center);
                const double r = circ_obs->radius + margin;
                const double step = (2.0 * std::numbers::pi) / kCircleSides;
                const double outer_r = r / std::cos(step * 0.5);
                std::vector<Point2D> oct_pts;
                oct_pts.reserve(kCircleSides);
                for (int i = 0; i < kCircleSides; ++i) {
                    const double ang = (static_cast<double>(i) + 0.5) * step;
                    oct_pts.push_back({c_loc.x + outer_r * std::cos(ang), c_loc.y + outer_r * std::sin(ang)});
                }
                const Area2D poly = Area2D::from_polygon(oct_pts);
                if (!poly.is_empty()) {
                    expanded.push_back(poly);
                }
            }
        }
    }

    const Area2D obstacle_area = Area2D::union_all(expanded);
    if (obstacle_area.is_empty()) {
        return std::nullopt;
    }

    const Bounds2D ob = obstacle_area.bounding_rect();
    double min_x = ob.min_x;
    double min_y = ob.min_y;
    double max_x = ob.max_x;
    double max_y = ob.max_y;
    auto grow = [&](const GeoPoint& c) {
        const Point2D p = proj.to_local(c);
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    };
    for (const auto& c : survey_polygon) {
        grow(c);
    }
    for (const auto& c : extra_coords) {
        grow(c);
    }
    grow(home_coord);

    const double pad = margin + 10.0;
    const Area2D free_area =
        Area2D::from_rect(min_x - pad, min_y - pad, max_x + pad, max_y + pad).subtracted(obstacle_area);
    if (free_area.is_empty()) {
        return std::nullopt;
    }
    return SwapObstacleContext{proj, SurveyPathPlanner(free_area)};
}

std::vector<GeoPoint> route_between_coords(
    std::optional<SwapObstacleContext>& swap_ctx,
    const GeoPoint& from_coord,
    const GeoPoint& to_coord) {
    if (geo_distance(from_coord, to_coord) < 0.25) {
        return {from_coord, to_coord};
    }
    if (swap_ctx.has_value()) {
        const auto path = swap_ctx->planner.shortest_path(
            swap_ctx->proj.to_local(from_coord), swap_ctx->proj.to_local(to_coord));
        if (path.size() >= 2) {
            std::vector<GeoPoint> out;
            out.reserve(path.size());
            for (const auto& p : path) {
                out.push_back(swap_ctx->proj.to_geo(p));
            }
            return out;
        }
    }
    return {from_coord, to_coord};
}

}  // namespace

// =========================================================================
// SurveyPathPlanner
// =========================================================================

SurveyPathPlanner::SurveyPathPlanner(const Area2D& area) : area_(area) {
    for (const auto& ring : area_.rings()) {
        const size_t n = ring.size();
        for (size_t i = 0; i < n; ++i) {
            const Point2D& p1 = ring[i];
            const Point2D& p2 = ring[(i + 1) % n];
            if (pt_dist(p1, p2) > kGeometryTolerance) {
                edges_.push_back({p1, p2});
                if (!has_vertex(p1)) {
                    vertices_.push_back(p1);
                }
            }
        }
    }
}

bool SurveyPathPlanner::has_vertex(const Point2D& point) const {
    for (const auto& v : vertices_) {
        if (pt_dist(v, point) < kGeometryTolerance) {
            return true;
        }
    }
    return false;
}

bool SurveyPathPlanner::contains(const Point2D& point) const {
    if (area_.contains(point)) {
        return true;
    }
    for (const auto& edge : edges_) {
        if (distance_to_segment(point, edge) < kGeometryTolerance) {
            return true;
        }
    }
    return false;
}

std::vector<Line2D> SurveyPathPlanner::clip(const Line2D& line) const {
    std::vector<Line2D> result;
    const Point2D direction = line.b - line.a;
    const double length_sq = pt_dot(direction, direction);
    if (length_sq < kGeometryTolerance * kGeometryTolerance) {
        return result;
    }

    std::vector<double> params{0.0, 1.0};
    auto add_param = [&](const Point2D& pt) {
        const double t = pt_dot(pt - line.a, direction) / length_sq;
        if (t > 0.0 && t < 1.0) {
            params.push_back(t);
        }
    };

    for (const auto& edge : edges_) {
        const auto hit = segment_intersection(line, edge);
        if (hit.has_value()) {
            add_param(*hit);
        } else {
            if (distance_to_segment(edge.a, line) < kGeometryTolerance) {
                add_param(edge.a);
            }
            if (distance_to_segment(edge.b, line) < kGeometryTolerance) {
                add_param(edge.b);
            }
        }
    }

    std::sort(params.begin(), params.end());
    const double param_tol = kGeometryTolerance / std::sqrt(length_sq);
    std::vector<double> unique_params;
    unique_params.reserve(params.size());
    unique_params.push_back(params[0]);
    for (size_t i = 1; i < params.size(); ++i) {
        if (std::abs(params[i] - unique_params.back()) >= param_tol) {
            unique_params.push_back(params[i]);
        }
    }

    for (size_t i = 1; i < unique_params.size(); ++i) {
        const Point2D mid = line_point_at(line, (unique_params[i - 1] + unique_params[i]) * 0.5);
        if (contains(mid)) {
            const Line2D part{line_point_at(line, unique_params[i - 1]), line_point_at(line, unique_params[i])};
            if (!result.empty() && pt_dist(result.back().b, part.a) < kGeometryTolerance) {
                result.back().b = part.b;
            } else {
                result.push_back(part);
            }
        }
    }
    return result;
}

bool SurveyPathPlanner::is_clear(const Line2D& line) const {
    if (line_len(line) < kGeometryTolerance) {
        return contains(line.a);
    }
    const auto parts = clip(line);
    return parts.size() == 1 && pt_dist(parts[0].a, line.a) < kGeometryTolerance &&
           pt_dist(parts[0].b, line.b) < kGeometryTolerance;
}

void SurveyPathPlanner::build_graph() {
    const size_t n = vertices_.size();
    graph_.assign(n, {});
    for (size_t i = 0; i < n; ++i) {
        const Point2D& vi = vertices_[i];
        for (size_t j = i + 1; j < n; ++j) {
            const Point2D& vj = vertices_[j];
            if (is_clear({vi, vj})) {
                const double dist = pt_dist(vi, vj);
                graph_[i].emplace_back(static_cast<int>(j), dist);
                graph_[j].emplace_back(static_cast<int>(i), dist);
            }
        }
    }
    graph_built_ = true;
}

std::vector<Point2D> SurveyPathPlanner::shortest_path(const Point2D& start, const Point2D& end) {
    if (is_clear({start, end})) {
        return {start, end};
    }
    if (!graph_built_) {
        build_graph();
    }

    const size_t n = vertices_.size();
    const double inf = std::numeric_limits<double>::infinity();
    std::vector<double> distances(n, inf);
    std::vector<double> to_end(n, inf);
    std::vector<int> previous(n, -1);
    std::vector<uint8_t> visited(n, 0);

    for (size_t i = 0; i < n; ++i) {
        if (is_clear({start, vertices_[i]})) {
            distances[i] = pt_dist(start, vertices_[i]);
        }
        if (is_clear({vertices_[i], end})) {
            to_end[i] = pt_dist(vertices_[i], end);
        }
    }

    double best_distance = inf;
    int goal = -1;
    for (size_t iter = 0; iter < n; ++iter) {
        int current = -1;
        for (size_t i = 0; i < n; ++i) {
            if (!visited[i] && (current < 0 || distances[i] < distances[static_cast<size_t>(current)])) {
                current = static_cast<int>(i);
            }
        }
        if (current < 0 || !std::isfinite(distances[static_cast<size_t>(current)]) ||
            distances[static_cast<size_t>(current)] >= best_distance) {
            break;
        }
        const size_t cur = static_cast<size_t>(current);
        visited[cur] = 1;
        if (distances[cur] + to_end[cur] < best_distance) {
            best_distance = distances[cur] + to_end[cur];
            goal = current;
        }
        for (const auto& [nxt, cost] : graph_[cur]) {
            const double cand = distances[cur] + cost;
            if (cand < distances[static_cast<size_t>(nxt)]) {
                distances[static_cast<size_t>(nxt)] = cand;
                previous[static_cast<size_t>(nxt)] = current;
            }
        }
    }

    if (goal < 0) {
        return {};
    }
    std::vector<Point2D> result;
    result.push_back(end);
    for (int idx = goal; idx >= 0; idx = previous[static_cast<size_t>(idx)]) {
        result.push_back(vertices_[static_cast<size_t>(idx)]);
    }
    result.push_back(start);
    std::reverse(result.begin(), result.end());
    return result;
}

std::vector<CoverageSegment> SurveyPathPlanner::optimize_order(
    const std::vector<CoverageSegment>& segments,
    const std::optional<FreeEnds>& free_ends) {
    if (segments.size() < (free_ends ? 2u : 4u)) {
        return segments;
    }

    std::vector<int> sweep_order;
    std::vector<int> sweeps;
    sweep_order.reserve(segments.size());
    sweeps.reserve(segments.size());
    int sweep = 0;
    for (size_t i = 0; i < segments.size(); ++i) {
        sweep_order.push_back(static_cast<int>(i * 2));
        if (i > 0) {
            const Point2D prev_vec = segments[i - 1].coverage.b - segments[i - 1].coverage.a;
            const Point2D curr_vec = segments[i].coverage.b - segments[i].coverage.a;
            if (std::abs(pt_dot(prev_vec, curr_vec)) <
                0.5 * line_len(segments[i - 1].coverage) * line_len(segments[i].coverage)) {
                ++sweep;
            }
        }
        sweeps.push_back(sweep);
    }

    auto endpoint = [&](int index) -> const Point2D& {
        const CoverageSegment& seg = segments[static_cast<size_t>(index >> 1)];
        return (index & 1) ? seg.flight.b : seg.flight.a;
    };

    std::unordered_map<uint64_t, double> dist_cache;
    auto distance = [&](int src, int dst) -> double {
        const uint32_t a = static_cast<uint32_t>(std::min(src, dst));
        const uint32_t b = static_cast<uint32_t>(std::max(src, dst));
        const uint64_t key = (static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b);
        if (const auto it = dist_cache.find(key); it != dist_cache.end()) {
            return it->second;
        }
        const auto path = shortest_path(endpoint(src), endpoint(dst));
        double len = std::numeric_limits<double>::infinity();
        if (!path.empty()) {
            len = 0.0;
            for (size_t k = 1; k < path.size(); ++k) {
                len += pt_dist(path[k - 1], path[k]);
            }
        }
        dist_cache.emplace(key, len);
        return len;
    };

    auto straight = [&](int src, int dst) { return pt_dist(endpoint(src), endpoint(dst)); };

    using Order = std::vector<int>;
    constexpr int kOutside = -1;  // the open side of the first and last segment
    auto leg = [&](auto&& measure, int src, int dst) -> double {
        if (src == kOutside) {
            return free_ends->from ? pt_dist(*free_ends->from, endpoint(dst)) : 0.0;
        }
        if (dst == kOutside) {
            return free_ends->to ? pt_dist(endpoint(src), *free_ends->to) : 0.0;
        }
        return measure(src, dst);
    };
    auto exit_before = [&](const Order& order, int i) {
        return i > 0 ? order[static_cast<size_t>(i - 1)] ^ 1 : kOutside;
    };
    auto entry_at = [&](const Order& order, int i) {
        return i < static_cast<int>(order.size()) ? order[static_cast<size_t>(i)] : kOutside;
    };
    auto sweep_of = [&](int index) { return sweeps[static_cast<size_t>(index >> 1)]; };
    auto flip_run = [](Order::iterator begin, Order::iterator end) {
        std::reverse(begin, end);
        std::for_each(begin, end, [](int& index) { index ^= 1; });
    };

    constexpr int kMaxPasses = 4;
    constexpr int kSearchWindow = 64;
    constexpr int kMaxMoved = 3;
    const int count = static_cast<int>(sweep_order.size());

    // Reverse [first..last] and flip each segment's direction bit where that shortens the route.
    auto reverse_pass = [&](Order& order, bool open) {
        const int lowest = open ? 0 : 1;
        const int highest = count - (open ? 1 : 2);
        bool improved = false;
        for (int first = lowest; first <= highest; ++first) {
            const int before = exit_before(order, first);
            const int start = order[static_cast<size_t>(first)];
            const int last_cand = std::min(first + kSearchWindow, highest);
            for (int last = first; last <= last_cand; ++last) {
                if (sweep_of(order[static_cast<size_t>(last)]) != sweep_of(start)) {
                    break;
                }
                const int end = order[static_cast<size_t>(last)] ^ 1;
                const int after = entry_at(order, last + 1);
                const double original = leg(distance, before, start) + leg(distance, end, after);
                const double lower_bound = leg(straight, before, end) + leg(straight, start, after);
                if (lower_bound + kRoutingTolerance >= original ||
                    leg(distance, before, end) + leg(distance, start, after) + kRoutingTolerance >= original) {
                    continue;
                }
                flip_run(order.begin() + first, order.begin() + last + 1);
                improved = true;
                break;
            }
        }
        return improved;
    };

    // Move a short run of segments to another gap of the same sweep, either way round.
    auto try_move = [&](Order& order, int first, int length) {
        const int past = first + length;
        const int sweep_index = sweep_of(order[static_cast<size_t>(first)]);
        if (past > count || sweep_of(order[static_cast<size_t>(past - 1)]) != sweep_index) {
            return false;
        }
        const int before = exit_before(order, first);
        const int start = order[static_cast<size_t>(first)];
        const int end = order[static_cast<size_t>(past - 1)] ^ 1;
        const int after = entry_at(order, past);
        if (before == kOutside && after == kOutside) {
            return false;
        }
        const double around = leg(distance, before, start) + leg(distance, end, after);
        const double closed = leg(distance, before, after);
        if (closed + kRoutingTolerance >= around) {
            return false;
        }
        const int stop = std::min(count, past + kSearchWindow);
        for (int gap = std::max(0, first - kSearchWindow); gap <= stop; ++gap) {
            if (gap >= first && gap <= past) {
                continue;
            }
            const int left = exit_before(order, gap);
            const int right = entry_at(order, gap);
            if ((left == kOutside || sweep_of(left) != sweep_index) &&
                (right == kOutside || sweep_of(right) != sweep_index)) {
                continue;
            }
            const double original = around + leg(distance, left, right);
            for (const bool flipped : {false, true}) {
                const int head = flipped ? end : start;
                const int tail = flipped ? start : end;
                if (closed + leg(straight, left, head) + leg(straight, tail, right) + kRoutingTolerance >= original ||
                    closed + leg(distance, left, head) + leg(distance, tail, right) + kRoutingTolerance >= original) {
                    continue;
                }
                if (flipped) {
                    flip_run(order.begin() + first, order.begin() + past);
                }
                if (gap > first) {
                    std::rotate(order.begin() + first, order.begin() + past, order.begin() + gap);
                } else {
                    std::rotate(order.begin() + gap, order.begin() + first, order.begin() + past);
                }
                return true;
            }
        }
        return false;
    };
    auto move_pass = [&](Order& order) {
        bool improved = false;
        for (int first = 0; first < count; ++first) {
            for (int length = 1; length <= kMaxMoved; ++length) {
                if (try_move(order, first, length)) {
                    improved = true;
                    break;
                }
            }
        }
        return improved;
    };

    auto search = [&](Order order) {
        for (int pass = 0; pass < kMaxPasses && reverse_pass(order, false); ++pass) {
        }
        for (int pass = 0; free_ends && pass < kMaxPasses; ++pass) {
            const bool reversed = reverse_pass(order, true);
            const bool moved = move_pass(order);
            if (!reversed && !moved) {
                break;
            }
        }
        return order;
    };

    Order order = search(sweep_order);
    if (free_ends) {
        // Both flight directions of the sweep are tried, because neither end is given.
        auto route_length = [&](const Order& candidate) {
            double total = leg(distance, exit_before(candidate, count), kOutside);
            for (int i = 0; i < count; ++i) {
                total += leg(distance, exit_before(candidate, i), candidate[static_cast<size_t>(i)]);
            }
            return total;
        };
        Order other = sweep_order;
        for (int& index : other) {
            index ^= 1;
        }
        other = search(std::move(other));
        if (route_length(other) + kRoutingTolerance < route_length(order)) {
            order = std::move(other);
        }
    }

    std::vector<CoverageSegment> optimized;
    optimized.reserve(order.size());
    for (const int idx : order) {
        const CoverageSegment& orig = segments[static_cast<size_t>(idx >> 1)];
        if (idx & 1) {
            optimized.push_back({
                {orig.coverage.b, orig.coverage.a},
                {orig.flight.b, orig.flight.a},
            });
        } else {
            optimized.push_back(orig);
        }
    }
    return optimized;
}

// =========================================================================
// Public Planning & Optimization API
// =========================================================================

PlanResult plan_survey(
    const std::vector<GeoPoint>& survey_polygon,
    const std::vector<Obstacle>& obstacles,
    const SurveyOptions& options) {
    if (options.auto_optimize) {
        OptimizeOptions opt_opts;
        opt_opts.min_coverage_ratio = options.min_coverage_ratio;
        return optimize_survey(survey_polygon, obstacles, options, opt_opts).result;
    }
    return plan_survey_single(survey_polygon, obstacles, options);
}

PlanResult plan_survey(const MissionInput& mission) {
    return plan_survey(mission.survey_polygon, mission.obstacles, mission.options);
}

OptimizationResult optimize_survey(
    const std::vector<GeoPoint>& survey_polygon,
    const std::vector<Obstacle>& obstacles,
    const SurveyOptions& options,
    const OptimizeOptions& opt_options) {
    const int c_step = std::max(1, opt_options.coarse_step);
    const int f_rad = std::max(0, opt_options.fine_radius);
    const int f_step = std::max(1, opt_options.fine_step);
    const double min_cov_ratio = opt_options.min_coverage_ratio;

    SurveyOptions base_single_opts = options;
    base_single_opts.auto_optimize = false;

    SurveyOptions effective_opts = base_single_opts;
    if (opt_options.clear_start_vertex) {
        effective_opts.start_vertex_index = std::nullopt;
    }
    effective_opts.optimize_order = true;

    const PlanResult baseline = plan_survey_single(survey_polygon, obstacles, base_single_opts);
    std::optional<double> baseline_dist = std::nullopt;
    if (baseline.ok && baseline.stats.has_value() && baseline.stats->transect_count > 0) {
        baseline_dist = baseline.stats->total_distance;
    }
    const EntryLocation default_entry = static_cast<EntryLocation>(static_cast<int>(effective_opts.entry_point) & 3);

    if (survey_polygon.size() < 3) {
        OptimizationResult out;
        out.ok = false;
        out.result = baseline;
        out.best_angle = static_cast<double>(normalize_optimal_angle(options.grid_angle));
        out.best_entry_point = default_entry;
        out.best_options = effective_opts;
        out.baseline_distance = std::nullopt;
        out.evaluated_candidates = 1;
        return out;
    }

    std::map<std::pair<int, int>, CandidateRecord> eval_cache;
    std::vector<const CandidateRecord*> valid_candidates;

    auto evaluate = [&](double angle_deg, int entry_int) -> const CandidateRecord& {
        const int norm_angle = normalize_optimal_angle(angle_deg);
        const int norm_entry_int = ((entry_int % 4) + 4) % 4;
        const EntryLocation norm_entry = static_cast<EntryLocation>(norm_entry_int);
        const std::pair<int, int> key{norm_angle, norm_entry_int};
        if (const auto it = eval_cache.find(key); it != eval_cache.end()) {
            return it->second;
        }
        SurveyOptions cand_opts = effective_opts;
        cand_opts.grid_angle = static_cast<double>(norm_angle);
        cand_opts.entry_point = norm_entry;
        cand_opts.auto_optimize = false;
        PlanResult res = plan_survey_single(survey_polygon, obstacles, cand_opts);
        const bool is_valid =
            res.ok && res.stats.has_value() && res.stats->transect_count > 0 && res.stats->coverage_distance > 0.0;
        auto [it, inserted] = eval_cache.emplace(
            key, CandidateRecord{norm_angle, norm_entry, cand_opts, std::move(res)});
        if (inserted && is_valid) {
            valid_candidates.push_back(&it->second);
        }
        return it->second;
    };

    // Phase 1: Coarse angle sweep + survey & obstacle edge directions
    std::set<int> coarse_set{normalize_optimal_angle(options.grid_angle), 0, 90};
    for (int a = -90 + c_step; a <= 90; a += c_step) {
        coarse_set.insert(normalize_optimal_angle(static_cast<double>(a)));
    }
    for (const int edge_ang : collect_geometry_edge_angles(survey_polygon, obstacles)) {
        coarse_set.insert(edge_ang);
    }

    for (const int ang : coarse_set) {
        evaluate(static_cast<double>(ang), static_cast<int>(default_entry));
    }

    // Phase 2: Fine 1-degree refinement around top 2 distinct coverage-qualified coarse winners
    if (!valid_candidates.empty() && f_rad > 0) {
        auto sorted_coarse = select_coverage_qualified(valid_candidates, effective_opts, min_cov_ratio);
        std::sort(sorted_coarse.begin(), sorted_coarse.end(), [](const CandidateRecord* a, const CandidateRecord* b) {
            return candidate_sort_key(*a) < candidate_sort_key(*b);
        });
        std::vector<int> centers{sorted_coarse[0]->angle};
        for (size_t i = 1; i < sorted_coarse.size() && centers.size() < 2; ++i) {
            if (circular_angle_diff_deg(static_cast<double>(sorted_coarse[i]->angle),
                                        static_cast<double>(centers[0])) >= 5.0) {
                centers.push_back(sorted_coarse[i]->angle);
            }
        }
        for (size_t idx = 0; idx < centers.size(); ++idx) {
            const int rad = idx == 0 ? f_rad : std::min(4, f_rad);
            for (int d = -rad; d <= rad; d += f_step) {
                evaluate(static_cast<double>(centers[idx] + d), static_cast<int>(default_entry));
            }
        }
    }

    // Phase 3: Entry corner refinement when start corner isn't pinned and Home doesn't lock entry
    const bool has_valid_start = effective_opts.start_vertex_index.has_value() &&
                                 *effective_opts.start_vertex_index >= 0 &&
                                 *effective_opts.start_vertex_index < static_cast<int>(survey_polygon.size());
    const bool home_controls_entry = effective_opts.home_position.has_value() && effective_opts.route_approach;

    if (opt_options.optimize_entry && !has_valid_start && !home_controls_entry && !valid_candidates.empty()) {
        auto sorted_refined = select_coverage_qualified(valid_candidates, effective_opts, min_cov_ratio);
        std::sort(sorted_refined.begin(), sorted_refined.end(),
                  [](const CandidateRecord* a, const CandidateRecord* b) {
                      return candidate_sort_key(*a) < candidate_sort_key(*b);
                  });
        std::vector<int> top_angles;
        for (const auto* rec : sorted_refined) {
            if (std::find(top_angles.begin(), top_angles.end(), rec->angle) == top_angles.end()) {
                top_angles.push_back(rec->angle);
                if (top_angles.size() >= 2) {
                    break;
                }
            }
        }
        for (const int ang : top_angles) {
            for (int entry = 0; entry < 4; ++entry) {
                evaluate(static_cast<double>(ang), entry);
            }
        }
    }

    if (valid_candidates.empty()) {
        OptimizationResult out;
        out.ok = false;
        out.result = baseline;
        out.best_angle = static_cast<double>(normalize_optimal_angle(options.grid_angle));
        out.best_entry_point = default_entry;
        out.best_options = effective_opts;
        out.baseline_distance = baseline_dist;
        out.evaluated_candidates = static_cast<int>(eval_cache.size());
        return out;
    }

    const double final_min_cov = compute_min_coverage_threshold(valid_candidates, effective_opts, min_cov_ratio);
    const auto final_pool = select_coverage_qualified(valid_candidates, effective_opts, min_cov_ratio);
    const CandidateRecord* best = *std::min_element(
        final_pool.begin(), final_pool.end(), [](const CandidateRecord* a, const CandidateRecord* b) {
            return candidate_sort_key(*a) < candidate_sort_key(*b);
        });

    int best_angle = best->angle;
    EntryLocation best_entry = best->entry;
    SurveyOptions best_opts = best->opts;
    PlanResult best_res = best->result;

    const bool baseline_qualifies = baseline.ok && baseline.stats.has_value() && !opt_options.clear_start_vertex &&
                                    baseline.stats->coverage_distance >= final_min_cov;
    if (baseline_qualifies && best_res.stats.has_value() &&
        baseline.stats->total_distance + 1e-4 < best_res.stats->total_distance) {
        best_angle = normalize_optimal_angle(options.grid_angle);
        best_entry = default_entry;
        best_opts = base_single_opts;
        best_opts.grid_angle = static_cast<double>(best_angle);
        best_res = baseline;
    }

    const double best_dist = best_res.stats.has_value() ? best_res.stats->total_distance : 0.0;
    const double improvement_meters =
        (baseline_dist.has_value() && *baseline_dist > best_dist + 0.05) ? (*baseline_dist - best_dist) : 0.0;
    const double improvement_pct =
        (baseline_dist.has_value() && *baseline_dist > 0.0 && improvement_meters > 0.0)
            ? (improvement_meters / *baseline_dist) * 100.0
            : 0.0;

    best_res.auto_optimized = true;
    best_res.optimal_angle = static_cast<double>(best_angle);
    best_res.evaluated_candidates = static_cast<int>(eval_cache.size());
    best_opts.auto_optimize = true;

    OptimizationResult out;
    out.ok = true;
    out.result = std::move(best_res);
    out.best_angle = static_cast<double>(best_angle);
    out.best_entry_point = best_entry;
    out.best_options = std::move(best_opts);
    out.baseline_distance = baseline_dist;
    out.improvement_meters = improvement_meters;
    out.improvement_percent = improvement_pct;
    out.evaluated_candidates = static_cast<int>(eval_cache.size());
    return out;
}

OptimizationResult optimize_survey(const MissionInput& mission, const OptimizeOptions& opt_options) {
    return optimize_survey(mission.survey_polygon, mission.obstacles, mission.options, opt_options);
}

// =========================================================================
// Camera Overlap / GSD Calculator
// =========================================================================

const std::vector<CameraPreset>& camera_presets() {
    static const std::vector<CameraPreset> kPresets = {
        {"mavic3e", "DJI Mavic 3 Enterprise (M3E)", 17.3, 13.0, 12.29, 5280, 3956},
        {"p4rtk", "DJI Phantom 4 RTK", 13.2, 8.8, 8.8, 5472, 3648},
        {"matrice30", "DJI Matrice 30 Wide", 6.4, 4.8, 4.5, 4000, 3000},
        {"sony_rx1r2", "Sony RX1R II (35mm FF)", 35.9, 24.0, 35.0, 7952, 5304},
        {"sony_a6000", "Sony A6000 (20mm APS-C)", 23.5, 15.6, 20.0, 6000, 4000},
    };
    return kPresets;
}

CameraFootprint compute_camera_footprint(const CameraFootprintOptions& options) {
    const auto& presets = camera_presets();
    const CameraPreset* base = &presets[0];
    for (const auto& p : presets) {
        if (p.id == options.preset) {
            base = &p;
            break;
        }
    }

    const double alt = std::max(1.0, options.altitude);
    const double sw = std::max(0.1, options.sensor_width_mm.value_or(base->sensor_width_mm));
    const double sh = std::max(0.1, options.sensor_height_mm.value_or(base->sensor_height_mm));
    const double fl = std::max(0.1, options.focal_length_mm.value_or(base->focal_length_mm));
    const int iw = std::max(1, options.image_width_px.value_or(base->image_width_px));
    const int ih = std::max(1, options.image_height_px.value_or(base->image_height_px));
    const double f_ov = std::clamp(options.front_overlap, 0.0, 95.0);
    const double s_ov = std::clamp(options.side_overlap, 0.0, 95.0);

    const double across_sensor = options.landscape ? sw : sh;
    const double along_sensor = options.landscape ? sh : sw;
    const double footprint_w = (alt * across_sensor) / fl;
    const double footprint_h = (alt * along_sensor) / fl;
    const double gsd_cm = ((alt * sw) / (fl * static_cast<double>(iw))) * 100.0;
    const double spacing_m = std::max(1.0, footprint_w * (1.0 - s_ov / 100.0));
    const double trigger_m = std::max(1.0, footprint_h * (1.0 - f_ov / 100.0));

    CameraFootprint out;
    out.preset = options.preset.empty() ? base->id : options.preset;
    out.altitude = alt;
    out.sensor_width_mm = sw;
    out.sensor_height_mm = sh;
    out.focal_length_mm = fl;
    out.image_width_px = iw;
    out.image_height_px = ih;
    out.front_overlap = f_ov;
    out.side_overlap = s_ov;
    out.landscape = options.landscape;
    out.footprint_width_m = round_to(footprint_w, 2);
    out.footprint_height_m = round_to(footprint_h, 2);
    out.gsd_cm_per_px = round_to(gsd_cm, 2);
    out.spacing = round_to(spacing_m, 1);
    out.trigger_distance = round_to(trigger_m, 1);
    return out;
}

// =========================================================================
// Multi-Battery Mission Splitter
// =========================================================================

BatterySplitResult split_mission_by_battery(
    const PlanResult& result,
    const std::vector<GeoPoint>& survey_polygon,
    const std::vector<Obstacle>& obstacles,
    const SurveyOptions& options,
    double max_flight_time_sec,
    double reserve_percent) {
    static const std::array<const char*, 8> kPalette = {
        "#facc15", "#fb923c", "#4ade80", "#f472b6", "#a78bfa", "#34d399", "#f87171", "#60a5fa",
    };

    const double max_sec = std::max(60.0, max_flight_time_sec);
    const double res_pct = std::clamp(reserve_percent, 0.0, 60.0);
    const double usable_sec = max_sec * (1.0 - res_pct / 100.0);

    BatterySplitResult out;
    out.max_flight_time_sec = max_sec;
    out.reserve_percent = res_pct;
    out.usable_time_sec = usable_sec;

    if (!result.ok || result.transects.empty() || result.waypoints.empty()) {
        out.ok = false;
        return out;
    }

    const double speed = std::max(0.5, options.speed);
    const double altitude = std::max(1.0, options.altitude);
    const double trigger_dist = std::max(0.0, options.trigger_distance);
    const bool hover_mode = options.hover_and_capture;
    const GeoPoint home = options.home_position.value_or(result.waypoints.front().coord);
    const bool use_home_legs = options.home_position.has_value();

    std::vector<GeoPoint> sample_coords;
    sample_coords.reserve(result.waypoints.size());
    for (const auto& w : result.waypoints) {
        sample_coords.push_back(w.coord);
    }
    auto swap_ctx = build_swap_obstacle_planner(survey_polygon, obstacles, home, sample_coords, options.clearance);

    auto raw_transects = result.transects;
    if (result.approach_points.size() > 2) {
        auto& first = raw_transects.front();
        const auto count = std::min(result.approach_points.size() - 2, first.size());
        first.erase(first.begin(), first.begin() + static_cast<std::ptrdiff_t>(count));
    }

    struct TransectUnit {
        std::vector<TransectPoint> core;
        std::vector<TransectPoint> trailing;
        GeoPoint entry;
        GeoPoint exit;
        double core_dist = 0.0;
        int core_hover = 0;
    };

    std::vector<TransectUnit> units;
    units.reserve(raw_transects.size());
    for (const auto& tr : raw_transects) {
        if (tr.empty()) {
            continue;
        }
        size_t last_core = tr.size() - 1;
        for (int i = static_cast<int>(tr.size()) - 1; i >= 0; --i) {
            if (tr[static_cast<size_t>(i)].coord_type != CoordType::Interior) {
                last_core = static_cast<size_t>(i);
                break;
            }
        }
        TransectUnit u;
        u.core.assign(tr.begin(), tr.begin() + static_cast<std::ptrdiff_t>(last_core + 1));
        u.trailing.assign(tr.begin() + static_cast<std::ptrdiff_t>(last_core + 1), tr.end());
        u.entry = u.core.front().coord;
        u.exit = u.core.back().coord;
        for (size_t i = 0; i < u.core.size(); ++i) {
            if (u.core[i].coord_type == CoordType::InteriorHoverTrigger) {
                ++u.core_hover;
            }
            if (i > 0) {
                u.core_dist += geo_distance(u.core[i - 1].coord, u.core[i].coord);
            }
        }
        units.push_back(std::move(u));
    }

    struct BatteryGroup {
        std::vector<TransectUnit> units;
        std::vector<GeoPoint> approach;
        std::vector<GeoPoint> ret;
    };

    std::vector<BatteryGroup> groups;
    std::vector<TransectUnit> cur_group;
    double cur_dist = 0.0;
    int cur_hover = 0;
    std::vector<GeoPoint> cur_approach;

    for (const auto& unit : units) {
        if (cur_group.empty()) {
            cur_approach = route_between_coords(swap_ctx, home, unit.entry);
            cur_dist = (use_home_legs ? polyline_geo_dist(cur_approach) : 0.0) + unit.core_dist;
            cur_hover = unit.core_hover;
            cur_group.push_back(unit);
            continue;
        }

        const TransectUnit& prev_unit = cur_group.back();
        std::vector<GeoPoint> link_coords;
        link_coords.push_back(prev_unit.exit);
        for (const auto& tp : prev_unit.trailing) {
            link_coords.push_back(tp.coord);
        }
        link_coords.push_back(unit.entry);
        const double link_dist = polyline_geo_dist(link_coords);
        const auto ret_path = route_between_coords(swap_ctx, unit.exit, home);
        const double ret_dist = use_home_legs ? polyline_geo_dist(ret_path) : 0.0;

        const double projected_dist = cur_dist + link_dist + unit.core_dist + ret_dist;
        const double projected_time = projected_dist / speed + static_cast<double>(cur_hover + unit.core_hover) +
            (hover_mode ? 2.0 * (cur_group.size() + 1) : 0.0);

        if (projected_time > usable_sec) {
            groups.push_back({
                std::move(cur_group),
                std::move(cur_approach),
                route_between_coords(swap_ctx, prev_unit.exit, home),
            });
            cur_group.clear();
            cur_approach = route_between_coords(swap_ctx, home, unit.entry);
            cur_dist = (use_home_legs ? polyline_geo_dist(cur_approach) : 0.0) + unit.core_dist;
            cur_hover = unit.core_hover;
            cur_group.push_back(unit);
        } else {
            cur_dist += link_dist + unit.core_dist;
            cur_hover += unit.core_hover;
            cur_group.push_back(unit);
        }
    }

    if (!cur_group.empty()) {
        const GeoPoint last_exit = cur_group.back().exit;
        groups.push_back({
            std::move(cur_group),
            std::move(cur_approach),
            route_between_coords(swap_ctx, last_exit, home),
        });
    }

    const size_t total_batteries = groups.size();
    out.missions.reserve(total_batteries);

    for (size_t g_idx = 0; g_idx < total_batteries; ++g_idx) {
        const auto& grp = groups[g_idx];
        std::vector<GeoPoint> approach_pts;
        if ((use_home_legs || g_idx > 0) && grp.approach.size() > 2) {
            approach_pts.assign(grp.approach.begin() + 1, grp.approach.end() - 1);
        }
        std::vector<GeoPoint> departure_pts;
        if ((use_home_legs || g_idx + 1 < total_batteries) && grp.ret.size() > 2) {
            departure_pts.assign(grp.ret.begin() + 1, grp.ret.end() - 1);
        }

        std::vector<std::vector<TransectPoint>> transects;
        transects.reserve(grp.units.size());
        for (size_t u_idx = 0; u_idx < grp.units.size(); ++u_idx) {
            const auto& u = grp.units[u_idx];
            std::vector<TransectPoint> tr;
            if (u_idx == 0 && !approach_pts.empty()) {
                for (const auto& p : approach_pts) {
                    tr.push_back({p, CoordType::Interior});
                }
            }
            tr.insert(tr.end(), u.core.begin(), u.core.end());
            if (u_idx + 1 < grp.units.size() && !u.trailing.empty()) {
                tr.insert(tr.end(), u.trailing.begin(), u.trailing.end());
            }
            if (u_idx + 1 == grp.units.size() && !departure_pts.empty()) {
                for (const auto& p : departure_pts) {
                    tr.push_back({p, CoordType::Interior});
                }
            }
            transects.push_back(std::move(tr));
        }

        std::vector<PlannedWaypoint> waypoints;
        std::vector<std::pair<GeoPoint, GeoPoint>> cov_segs;
        std::vector<std::pair<GeoPoint, GeoPoint>> trans_segs;
        int seq = 1;
        double total_dist = 0.0;
        double cov_dist = 0.0;
        double transit_dist = 0.0;
        int hover_shots = 0;
        bool in_cov = false;

        for (size_t ti = 0; ti < transects.size(); ++ti) {
            for (const auto& tp : transects[ti]) {
                PlannedWaypoint wp{seq++, tp.coord, tp.coord_type, static_cast<int>(ti), altitude};
                if (tp.coord_type == CoordType::InteriorHoverTrigger) {
                    ++hover_shots;
                }
                if (!waypoints.empty()) {
                    const PlannedWaypoint& prev_wp = waypoints.back();
                    const double d = geo_distance(prev_wp.coord, wp.coord);
                    total_dist += d;
                    if (in_cov) {
                        cov_dist += d;
                        cov_segs.emplace_back(prev_wp.coord, wp.coord);
                    } else {
                        transit_dist += d;
                        trans_segs.emplace_back(prev_wp.coord, wp.coord);
                    }
                }
                if (tp.coord_type == CoordType::SurveyEntry) {
                    in_cov = true;
                } else if (tp.coord_type == CoordType::SurveyExit) {
                    in_cov = false;
                }
                waypoints.push_back(wp);
            }
        }

        double transition_dist = 0.0;
        if ((use_home_legs || g_idx > 0) && !waypoints.empty()) {
            const double d_start = geo_distance(home, waypoints.front().coord);
            if (d_start > 0.05) {
                transition_dist += d_start;
            }
        }
        if ((use_home_legs || g_idx + 1 < total_batteries) && !waypoints.empty()) {
            const double d_end = geo_distance(waypoints.back().coord, home);
            if (d_end > 0.05) {
                transition_dist += d_end;
            }
        }
        total_dist += transition_dist;
        transit_dist += transition_dist;

        const double hover_delay =
            hover_mode ? static_cast<double>(hover_shots + static_cast<int>(transects.size()) * 2) : 0.0;
        const double est_time = total_dist / speed + hover_delay;
        if (est_time > usable_sec + 1e-6) {
            out.missions.clear();
            return out;
        }
        int cam_shots = 0;
        if (hover_mode) {
            cam_shots = hover_shots + static_cast<int>(transects.size()) * 2;
        } else if (trigger_dist > 0.0) {
            cam_shots = static_cast<int>(std::floor(cov_dist / trigger_dist)) + static_cast<int>(transects.size());
        }

        PlanStats part_stats;
        part_stats.transect_count = static_cast<int>(transects.size());
        part_stats.waypoint_count = static_cast<int>(waypoints.size());
        part_stats.total_distance = total_dist;
        part_stats.coverage_distance = cov_dist;
        part_stats.transit_distance = transit_dist;
        part_stats.transition_distance = transition_dist;
        if (result.stats.has_value()) {
            part_stats.raw_survey_area_sqm = result.stats->raw_survey_area_sqm;
            part_stats.survey_area_sqm = result.stats->survey_area_sqm;
            part_stats.effective_area_sqm = result.stats->effective_area_sqm;
        }
        part_stats.camera_shots = cam_shots;
        part_stats.hover_delay_seconds = hover_delay;
        part_stats.estimated_time_seconds = est_time;

        PlanResult part_result;
        part_result.ok = true;
        part_result.obstacle_avoidance_active = result.obstacle_avoidance_active;
        part_result.transects = transects;
        part_result.waypoints = waypoints;
        part_result.coverage_segments = cov_segs;
        part_result.transit_segments = trans_segs;
        part_result.approach_points = approach_pts;
        part_result.departure_points = departure_pts;
        part_result.expanded_obstacle_rings = result.expanded_obstacle_rings;
        part_result.effective_survey_rings = result.effective_survey_rings;
        part_result.adjusted_vertices = result.adjusted_vertices;
        part_result.boundary_adjusted = result.boundary_adjusted;
        part_result.start_vertex_index = result.start_vertex_index;
        part_result.auto_optimized = result.auto_optimized;
        part_result.optimal_angle = result.optimal_angle;
        part_result.evaluated_candidates = result.evaluated_candidates;
        part_result.stats = part_stats;

        BatteryMissionPart part;
        part.index = static_cast<int>(g_idx + 1);
        part.color = kPalette[g_idx % kPalette.size()];
        part.home_position = home;
        part.result = std::move(part_result);
        part.transects = std::move(transects);
        part.waypoints = std::move(waypoints);
        part.coverage_segments = std::move(cov_segs);
        part.transit_segments = std::move(trans_segs);
        part.approach_points = std::move(approach_pts);
        part.departure_points = std::move(departure_pts);
        part.total_distance = total_dist;
        part.coverage_distance = cov_dist;
        part.estimated_time_seconds = est_time;
        part.waypoint_count = part_stats.waypoint_count;
        part.transect_count = part_stats.transect_count;
        part.camera_shots = cam_shots;
        out.missions.push_back(std::move(part));
    }

    out.ok = true;
    out.battery_count = static_cast<int>(out.missions.size());
    return out;
}

// =========================================================================
// Simulation Track Builder & Sampler
// =========================================================================

std::optional<SimulationTrack> build_simulation_track(
    const PlanResult& result,
    const SurveyOptions& options) {
    if (!result.ok || result.waypoints.size() < 2) {
        return std::nullopt;
    }
    const double speed = std::max(0.5, options.speed > 0.0 ? options.speed : 6.0);

    struct RawPoint {
        GeoPoint coord;
        std::string label;
        int seq = 0;
        CoordType ctype = CoordType::Interior;
        std::string role;
    };

    std::vector<RawPoint> raw_points;
    const PlannedWaypoint& first_wp = result.waypoints.front();
    const PlannedWaypoint& last_wp = result.waypoints.back();

    if (options.home_position.has_value() && options.route_approach &&
        geo_distance(*options.home_position, first_wp.coord) > 0.05) {
        raw_points.push_back({*options.home_position, "Home", 0, CoordType::Interior, "home-start"});
    }

    size_t first_body = 0;
    while (first_body < result.waypoints.size() &&
           result.waypoints[first_body].coord_type == CoordType::Interior) {
        ++first_body;
    }
    int last_body = static_cast<int>(result.waypoints.size()) - 1;
    while (last_body >= 0 && result.waypoints[static_cast<size_t>(last_body)].coord_type == CoordType::Interior) {
        --last_body;
    }

    for (size_t i = 0; i < result.waypoints.size(); ++i) {
        const auto& wp = result.waypoints[i];
        const std::string role =
            i < first_body ? "approach-wp" : (static_cast<int>(i) > last_body ? "return-wp" : "waypoint");
        raw_points.push_back({wp.coord, "WP " + std::to_string(wp.seq), wp.seq, wp.coord_type, role});
    }

    if (options.home_position.has_value() && options.route_return &&
        geo_distance(last_wp.coord, *options.home_position) > 0.05) {
        raw_points.push_back(
            {*options.home_position, "Home (RTL)", last_wp.seq + 1, CoordType::Interior, "home-end"});
    }

    if (raw_points.size() < 2) {
        return std::nullopt;
    }

    SimulationTrack track;
    track.speed = speed;
    double cum_dist = 0.0;
    double cum_time = 0.0;
    bool in_coverage = false;

    for (size_t i = 0; i < raw_points.size(); ++i) {
        const auto& rp = raw_points[i];
        if (i == 0) {
            const double hold = (options.hover_and_capture && rp.ctype == CoordType::SurveyEntry) ? 1.0 : 0.0;
            track.points.push_back({0, rp.coord, rp.label, rp.seq, rp.ctype, rp.role, 0.0, 0.0, hold, hold});
            cum_time += hold;
        } else {
            const SimulationPoint prev = track.points.back();
            const double dist = geo_distance(prev.coord, rp.coord);
            const double bearing =
                dist > 1e-4 ? geo_azimuth(prev.coord, rp.coord) : (!track.legs.empty() ? track.legs.back().bearing : 0.0);
            const double travel_time = dist / speed;

            std::string phase;
            if (prev.role == "home-start" || prev.role == "approach-wp" || rp.role == "approach-wp") {
                phase = "approach";
            } else if (rp.role == "home-end" || rp.role == "return-wp" || prev.role == "return-wp") {
                phase = "return";
            } else if (in_coverage &&
                       (rp.ctype == CoordType::SurveyExit || rp.ctype == CoordType::InteriorHoverTrigger)) {
                phase = "coverage";
            } else if ((prev.coord_type == CoordType::Turnaround && rp.ctype == CoordType::SurveyEntry) ||
                       (prev.coord_type == CoordType::SurveyExit && rp.ctype == CoordType::Turnaround)) {
                phase = "turnaround";
            } else {
                phase = "detour";
            }

            const double start_dist = cum_dist;
            const double start_time = cum_time;
            cum_dist += dist;
            cum_time += travel_time;

            const bool is_capture =
                options.hover_and_capture &&
                (rp.ctype == CoordType::SurveyEntry || rp.ctype == CoordType::SurveyExit ||
                 rp.ctype == CoordType::InteriorHoverTrigger);
            const double hold = is_capture ? 1.0 : 0.0;

            SimulationPoint node{
                static_cast<int>(i), rp.coord, rp.label, rp.seq, rp.ctype, rp.role,
                cum_dist, cum_time, cum_time + hold, hold,
            };
            track.points.push_back(node);
            track.legs.push_back({
                static_cast<int>(track.legs.size()),
                prev,
                node,
                dist,
                bearing,
                phase,
                start_dist,
                cum_dist,
                start_time,
                cum_time,
            });
            cum_time += hold;
        }

        if (rp.ctype == CoordType::SurveyEntry) {
            in_coverage = true;
        } else if (rp.ctype == CoordType::SurveyExit) {
            in_coverage = false;
        }
    }

    track.total_distance = cum_dist;
    track.total_time = cum_time;
    return track;
}

std::optional<SimulationSample> sample_simulation_track(
    const SimulationTrack& track,
    double elapsed_seconds) {
    if (track.legs.empty()) {
        return std::nullopt;
    }
    const double t_sec = std::clamp(elapsed_seconds, 0.0, track.total_time);

    for (size_t i = 0; i < track.points.size(); ++i) {
        const auto& pt = track.points[i];
        if (pt.hold_seconds > 0.0 && pt.arrival_time <= t_sec && t_sec < pt.departure_time) {
            const SimulationLeg& leg_ref = i < track.legs.size() ? track.legs[i] : track.legs.back();
            SimulationSample s;
            s.coord = pt.coord;
            s.bearing = leg_ref.bearing;
            s.phase = "hover";
            s.holding = true;
            s.leg_index = static_cast<int>(std::min(i, track.legs.size() - 1));
            s.leg = leg_ref;
            s.leg_progress = i < track.legs.size() ? 0.0 : 1.0;
            s.traveled_distance = pt.cumulative_distance;
            s.elapsed_time = t_sec;
            s.progress = track.total_time > 0.0 ? t_sec / track.total_time : 0.0;
            s.from_point = pt;
            s.to_point = pt;
            return s;
        }
    }

    const SimulationLeg* active_leg = &track.legs.back();
    for (const auto& leg : track.legs) {
        if (t_sec <= leg.end_time + 1e-9) {
            active_leg = &leg;
            break;
        }
    }

    const double dur = active_leg->end_time - active_leg->start_time;
    const double frac = dur > 1e-9 ? std::clamp((t_sec - active_leg->start_time) / dur, 0.0, 1.0) : 1.0;
    GeoPoint coord;
    if (active_leg->distance > 0.01) {
        coord = geo_at_distance_and_azimuth(active_leg->start.coord, active_leg->distance * frac, active_leg->bearing);
    } else {
        coord = {
            active_leg->start.coord.lat + (active_leg->end.coord.lat - active_leg->start.coord.lat) * frac,
            active_leg->start.coord.lon + (active_leg->end.coord.lon - active_leg->start.coord.lon) * frac,
            std::nullopt,
        };
    }

    SimulationSample s;
    s.coord = coord;
    s.bearing = active_leg->bearing;
    s.phase = active_leg->phase;
    s.holding = false;
    s.leg_index = active_leg->index;
    s.leg = *active_leg;
    s.leg_progress = frac;
    s.traveled_distance = active_leg->start_distance + active_leg->distance * frac;
    s.elapsed_time = t_sec;
    s.progress = track.total_time > 0.0 ? t_sec / track.total_time : 0.0;
    s.from_point = active_leg->start;
    s.to_point = active_leg->end;
    return s;
}

}  // namespace survey_obstacle_planner
