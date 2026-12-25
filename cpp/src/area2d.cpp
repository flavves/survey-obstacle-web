#include "survey_obstacle_planner/area2d.hpp"

#include <clipper2/clipper.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace survey_obstacle_planner {

namespace {

inline constexpr double kClipperScale = 100000.0;
inline constexpr double kInvClipperScale = 1.0 / kClipperScale;
inline constexpr double kMinAreaScaled = 1e-10 * kClipperScale * kClipperScale;

Clipper2Lib::Point64 to_c64(const Point2D& pt) {
    return Clipper2Lib::Point64(
        static_cast<int64_t>(std::llround(pt.x * kClipperScale)),
        static_cast<int64_t>(std::llround(pt.y * kClipperScale)));
}

Point2D from_c64(const Clipper2Lib::Point64& pt) {
    return {
        static_cast<double>(pt.x) * kInvClipperScale,
        static_cast<double>(pt.y) * kInvClipperScale,
    };
}

Clipper2Lib::Path64 to_path64(const std::vector<Point2D>& ring) {
    Clipper2Lib::Path64 path;
    path.reserve(ring.size());
    for (const auto& pt : ring) {
        path.push_back(to_c64(pt));
    }
    return path;
}

std::vector<Point2D> from_path64(const Clipper2Lib::Path64& path) {
    std::vector<Point2D> ring;
    ring.reserve(path.size());
    for (const auto& pt : path) {
        ring.push_back(from_c64(pt));
    }
    return ring;
}

Clipper2Lib::Paths64 clean_paths(const Clipper2Lib::Paths64& raw) {
    if (raw.empty()) {
        return {};
    }
    Clipper2Lib::Paths64 out;
    out.reserve(raw.size());
    for (const auto& p : raw) {
        if (p.size() >= 3 && std::abs(Clipper2Lib::Area(p)) > kMinAreaScaled) {
            out.push_back(p);
        }
    }
    return out;
}

}  // namespace

double signed_polygon_area(const std::vector<Point2D>& pts) {
    const size_t n = pts.size();
    if (n < 3) {
        return 0.0;
    }
    double area2 = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const Point2D& a = pts[i];
        const Point2D& b = pts[(i + 1) % n];
        area2 += a.x * b.y - b.x * a.y;
    }
    return area2 * 0.5;
}

struct Area2D::Impl {
    Clipper2Lib::Paths64 paths;
};

Area2D::Area2D() : impl_(std::make_unique<Impl>()) {}
Area2D::Area2D(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Area2D::~Area2D() = default;

Area2D::Area2D(const Area2D& other)
    : impl_(std::make_unique<Impl>(*other.impl_)) {}

Area2D& Area2D::operator=(const Area2D& other) {
    if (this != &other) {
        *impl_ = *other.impl_;
    }
    return *this;
}

Area2D::Area2D(Area2D&& other) noexcept = default;
Area2D& Area2D::operator=(Area2D&& other) noexcept = default;

Area2D Area2D::from_polygon(const std::vector<Point2D>& ring) {
    if (ring.size() < 3) {
        return Area2D{};
    }
    Clipper2Lib::Path64 path = to_path64(ring);
    if (Clipper2Lib::Area(path) < 0.0) {
        std::reverse(path.begin(), path.end());
    }
    auto impl = std::make_unique<Impl>();
    impl->paths = clean_paths(Clipper2Lib::Union(Clipper2Lib::Paths64{path}, Clipper2Lib::FillRule::NonZero));
    return Area2D(std::move(impl));
}

Area2D Area2D::from_oriented_ring_positive(const std::vector<Point2D>& ring, bool original_ccw) {
    if (ring.size() < 3) {
        return Area2D{};
    }
    Clipper2Lib::Path64 path = to_path64(ring);
    if (!original_ccw) {
        std::reverse(path.begin(), path.end());
    }
    auto impl = std::make_unique<Impl>();
    impl->paths = clean_paths(Clipper2Lib::Union(Clipper2Lib::Paths64{path}, Clipper2Lib::FillRule::Positive));
    return Area2D(std::move(impl));
}

Area2D Area2D::from_rect(double min_x, double min_y, double max_x, double max_y) {
    if (max_x <= min_x || max_y <= min_y) {
        return Area2D{};
    }
    return from_polygon({
        {min_x, min_y},
        {max_x, min_y},
        {max_x, max_y},
        {min_x, max_y},
    });
}

Area2D Area2D::union_all(const std::vector<Area2D>& areas) {
    Clipper2Lib::Paths64 combined;
    for (const auto& a : areas) {
        if (!a.is_empty()) {
            combined.insert(combined.end(), a.impl_->paths.begin(), a.impl_->paths.end());
        }
    }
    if (combined.empty()) {
        return Area2D{};
    }
    auto impl = std::make_unique<Impl>();
    impl->paths = clean_paths(Clipper2Lib::Union(combined, Clipper2Lib::FillRule::NonZero));
    return Area2D(std::move(impl));
}

bool Area2D::is_empty() const {
    return impl_->paths.empty();
}

double Area2D::total_area_sq_meters() const {
    double total_scaled = 0.0;
    for (const auto& p : impl_->paths) {
        total_scaled += Clipper2Lib::Area(p);
    }
    return std::max(0.0, total_scaled * (kInvClipperScale * kInvClipperScale));
}

Bounds2D Area2D::bounding_rect() const {
    Bounds2D b;
    if (impl_->paths.empty()) {
        return b;
    }
    int64_t min_x = std::numeric_limits<int64_t>::max();
    int64_t min_y = std::numeric_limits<int64_t>::max();
    int64_t max_x = std::numeric_limits<int64_t>::lowest();
    int64_t max_y = std::numeric_limits<int64_t>::lowest();
    for (const auto& path : impl_->paths) {
        for (const auto& pt : path) {
            min_x = std::min(min_x, pt.x);
            min_y = std::min(min_y, pt.y);
            max_x = std::max(max_x, pt.x);
            max_y = std::max(max_y, pt.y);
        }
    }
    if (min_x <= max_x && min_y <= max_y) {
        b.min_x = static_cast<double>(min_x) * kInvClipperScale;
        b.min_y = static_cast<double>(min_y) * kInvClipperScale;
        b.max_x = static_cast<double>(max_x) * kInvClipperScale;
        b.max_y = static_cast<double>(max_y) * kInvClipperScale;
        b.valid = true;
    }
    return b;
}

std::vector<std::vector<Point2D>> Area2D::rings() const {
    std::vector<std::vector<Point2D>> out;
    out.reserve(impl_->paths.size());
    for (const auto& p : impl_->paths) {
        if (p.size() >= 3) {
            out.push_back(from_path64(p));
        }
    }
    return out;
}

std::vector<std::vector<Point2D>> Area2D::outer_rings() const {
    std::vector<std::vector<Point2D>> out;
    for (const auto& p : impl_->paths) {
        if (p.size() >= 3 && Clipper2Lib::Area(p) > 0.0) {
            out.push_back(from_path64(p));
        }
    }
    return out;
}

Area2D Area2D::united(const Area2D& other) const {
    if (is_empty()) {
        return other;
    }
    if (other.is_empty()) {
        return *this;
    }
    auto impl = std::make_unique<Impl>();
    impl->paths = clean_paths(Clipper2Lib::Union(impl_->paths, other.impl_->paths, Clipper2Lib::FillRule::NonZero));
    return Area2D(std::move(impl));
}

Area2D Area2D::subtracted(const Area2D& other) const {
    if (is_empty() || other.is_empty()) {
        return *this;
    }
    auto impl = std::make_unique<Impl>();
    impl->paths = clean_paths(
        Clipper2Lib::Difference(impl_->paths, other.impl_->paths, Clipper2Lib::FillRule::NonZero));
    return Area2D(std::move(impl));
}

bool Area2D::intersects(const Area2D& other) const {
    if (is_empty() || other.is_empty()) {
        return false;
    }
    const Bounds2D a = bounding_rect();
    const Bounds2D b = other.bounding_rect();
    if (!a.valid || !b.valid || a.max_x < b.min_x || b.max_x < a.min_x || a.max_y < b.min_y || b.max_y < a.min_y) {
        return false;
    }
    const auto inter = clean_paths(
        Clipper2Lib::Intersect(impl_->paths, other.impl_->paths, Clipper2Lib::FillRule::NonZero));
    return !inter.empty();
}

Area2D Area2D::expanded(double distance, double miter_limit) const {
    if (distance <= 0.0 || is_empty()) {
        return *this;
    }
    const double ml = std::max(2.0, miter_limit);
    const auto inflated = Clipper2Lib::InflatePaths(
        impl_->paths,
        distance * kClipperScale,
        Clipper2Lib::JoinType::Miter,
        Clipper2Lib::EndType::Polygon,
        ml);
    auto impl = std::make_unique<Impl>();
    impl->paths = clean_paths(Clipper2Lib::Union(impl_->paths, inflated, Clipper2Lib::FillRule::NonZero));
    return Area2D(std::move(impl));
}

Area2D Area2D::shrunk(double distance, double miter_limit) const {
    if (distance <= 0.0 || is_empty()) {
        return *this;
    }
    const double ml = std::max(2.0, miter_limit);
    const auto deflated = Clipper2Lib::InflatePaths(
        impl_->paths,
        -distance * kClipperScale,
        Clipper2Lib::JoinType::Miter,
        Clipper2Lib::EndType::Polygon,
        ml);
    auto impl = std::make_unique<Impl>();
    impl->paths = clean_paths(Clipper2Lib::Union(deflated, Clipper2Lib::FillRule::NonZero));
    return Area2D(std::move(impl));
}

bool Area2D::contains(const Point2D& point) const {
    if (impl_->paths.empty()) {
        return false;
    }
    const Clipper2Lib::Point64 pt = to_c64(point);
    int nesting = 0;
    for (const auto& path : impl_->paths) {
        const auto res = Clipper2Lib::PointInPolygon(pt, path);
        if (res == Clipper2Lib::PointInPolygonResult::IsOn) {
            return true;
        }
        if (res == Clipper2Lib::PointInPolygonResult::IsInside) {
            nesting += (Clipper2Lib::Area(path) >= 0.0) ? 1 : -1;
        }
    }
    return nesting > 0;
}

}  // namespace survey_obstacle_planner
