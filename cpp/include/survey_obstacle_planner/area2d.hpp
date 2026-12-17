#pragma once

#include <memory>
#include <vector>

#include "survey_obstacle_planner/types.hpp"

namespace survey_obstacle_planner {

/// Qt-free 2D polygon CSG area backed by Clipper2 (pimpl keeps Clipper2 private to the library).
class Area2D {
public:
    Area2D();
    ~Area2D();
    Area2D(const Area2D& other);
    Area2D& operator=(const Area2D& other);
    Area2D(Area2D&& other) noexcept;
    Area2D& operator=(Area2D&& other) noexcept;

    /// Build a normalized polygon area from a vertex ring (CW or CCW).
    static Area2D from_polygon(const std::vector<Point2D>& ring);

    /// Build a positive-winding area from a possibly self-intersecting ring, discarding inverted bowtie ears.
    static Area2D from_oriented_ring_positive(const std::vector<Point2D>& ring, bool original_ccw);

    /// Build an axis-aligned rectangle area.
    static Area2D from_rect(double min_x, double min_y, double max_x, double max_y);

    /// Compute the union of multiple areas in one pass.
    static Area2D union_all(const std::vector<Area2D>& areas);

    bool is_empty() const;
    double total_area_sq_meters() const;
    Bounds2D bounding_rect() const;

    /// All rings (both outer shells and interior holes).
    std::vector<std::vector<Point2D>> rings() const;

    /// Outer shell rings only (positive orientation).
    std::vector<std::vector<Point2D>> outer_rings() const;

    Area2D united(const Area2D& other) const;
    Area2D subtracted(const Area2D& other) const;
    bool intersects(const Area2D& other) const;

    /// Outward miter offset (unioned with original area).
    Area2D expanded(double distance, double miter_limit = 2.0) const;

    /// Inward miter offset.
    Area2D shrunk(double distance, double miter_limit = 2.5) const;

    /// Point-in-area test (boundary counts as inside).
    bool contains(const Point2D& point) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    explicit Area2D(std::unique_ptr<Impl> impl);
};

double signed_polygon_area(const std::vector<Point2D>& pts);

}  // namespace survey_obstacle_planner
