//! Pure Rust 2D CSG polygon area backed by `clipper2-rust`.

use clipper2_rust::{
    area, difference_64, inflate_paths_64, intersect_64, point_in_polygon, union_64,
    union_subjects_64, EndType, FillRule, JoinType, Path64, Paths64, Point64, PointInPolygonResult,
};

use crate::types::{Bounds2D, Point2D};

const CLIPPER_SCALE: f64 = 100_000.0;
const INV_CLIPPER_SCALE: f64 = 1.0 / CLIPPER_SCALE;
const MIN_AREA_SCALED: f64 = 1e-10 * CLIPPER_SCALE * CLIPPER_SCALE;

fn to_c64(pt: Point2D) -> Point64 {
    Point64::new(
        (pt.x * CLIPPER_SCALE).round() as i64,
        (pt.y * CLIPPER_SCALE).round() as i64,
    )
}

fn from_c64(pt: Point64) -> Point2D {
    Point2D::new(
        pt.x as f64 * INV_CLIPPER_SCALE,
        pt.y as f64 * INV_CLIPPER_SCALE,
    )
}

fn to_path64(ring: &[Point2D]) -> Path64 {
    ring.iter().copied().map(to_c64).collect()
}

fn from_path64(path: &Path64) -> Vec<Point2D> {
    path.iter().copied().map(from_c64).collect()
}

fn clean_paths(raw: Paths64) -> Paths64 {
    raw.into_iter()
        .filter(|p| p.len() >= 3 && area(p).abs() > MIN_AREA_SCALED)
        .collect()
}

pub fn signed_polygon_area(pts: &[Point2D]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut area2 = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        area2 += a.x * b.y - b.x * a.y;
    }
    area2 * 0.5
}

#[derive(Debug, Clone, Default)]
pub struct Area2D {
    paths: Paths64,
}

impl Area2D {
    pub fn empty() -> Self {
        Self { paths: Vec::new() }
    }

    pub fn from_polygon(ring: &[Point2D]) -> Self {
        if ring.len() < 3 {
            return Self::empty();
        }
        let mut path = to_path64(ring);
        if area(&path) < 0.0 {
            path.reverse();
        }
        Self {
            paths: clean_paths(union_subjects_64(&vec![path], FillRule::NonZero)),
        }
    }

    pub fn from_oriented_ring_positive(ring: &[Point2D], original_ccw: bool) -> Self {
        if ring.len() < 3 {
            return Self::empty();
        }
        let mut path = to_path64(ring);
        if !original_ccw {
            path.reverse();
        }
        Self {
            paths: clean_paths(union_subjects_64(&vec![path], FillRule::Positive)),
        }
    }

    pub fn from_rect(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> Self {
        if max_x <= min_x || max_y <= min_y {
            return Self::empty();
        }
        Self::from_polygon(&[
            Point2D::new(min_x, min_y),
            Point2D::new(max_x, min_y),
            Point2D::new(max_x, max_y),
            Point2D::new(min_x, max_y),
        ])
    }

    pub fn union_all(areas: &[Area2D]) -> Self {
        let mut combined = Paths64::new();
        for a in areas {
            if !a.is_empty() {
                combined.extend(a.paths.iter().cloned());
            }
        }
        if combined.is_empty() {
            return Self::empty();
        }
        Self {
            paths: clean_paths(union_subjects_64(&combined, FillRule::NonZero)),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.paths.is_empty()
    }

    pub fn total_area_sq_meters(&self) -> f64 {
        let total_scaled: f64 = self.paths.iter().map(area).sum();
        (total_scaled * (INV_CLIPPER_SCALE * INV_CLIPPER_SCALE)).max(0.0)
    }

    pub fn bounding_rect(&self) -> Option<Bounds2D> {
        if self.paths.is_empty() {
            return None;
        }
        let mut min_x = i64::MAX;
        let mut min_y = i64::MAX;
        let mut max_x = i64::MIN;
        let mut max_y = i64::MIN;
        for path in &self.paths {
            for pt in path {
                min_x = min_x.min(pt.x);
                min_y = min_y.min(pt.y);
                max_x = max_x.max(pt.x);
                max_y = max_y.max(pt.y);
            }
        }
        if min_x <= max_x && min_y <= max_y {
            Some(Bounds2D {
                min_x: min_x as f64 * INV_CLIPPER_SCALE,
                min_y: min_y as f64 * INV_CLIPPER_SCALE,
                max_x: max_x as f64 * INV_CLIPPER_SCALE,
                max_y: max_y as f64 * INV_CLIPPER_SCALE,
            })
        } else {
            None
        }
    }

    pub fn rings(&self) -> Vec<Vec<Point2D>> {
        self.paths
            .iter()
            .filter(|p| p.len() >= 3)
            .map(from_path64)
            .collect()
    }

    pub fn outer_rings(&self) -> Vec<Vec<Point2D>> {
        self.paths
            .iter()
            .filter(|p| p.len() >= 3 && area(p) > 0.0)
            .map(from_path64)
            .collect()
    }

    pub fn united(&self, other: &Self) -> Self {
        if self.is_empty() {
            return other.clone();
        }
        if other.is_empty() {
            return self.clone();
        }
        Self {
            paths: clean_paths(union_64(&self.paths, &other.paths, FillRule::NonZero)),
        }
    }

    pub fn subtracted(&self, other: &Self) -> Self {
        if self.is_empty() || other.is_empty() {
            return self.clone();
        }
        Self {
            paths: clean_paths(difference_64(&self.paths, &other.paths, FillRule::NonZero)),
        }
    }

    pub fn intersects(&self, other: &Self) -> bool {
        if self.is_empty() || other.is_empty() {
            return false;
        }
        let (Some(a), Some(b)) = (self.bounding_rect(), other.bounding_rect()) else {
            return false;
        };
        if a.max_x < b.min_x || b.max_x < a.min_x || a.max_y < b.min_y || b.max_y < a.min_y {
            return false;
        }
        !clean_paths(intersect_64(&self.paths, &other.paths, FillRule::NonZero)).is_empty()
    }

    pub fn expanded(&self, distance: f64, miter_limit: f64) -> Self {
        if distance <= 0.0 || self.is_empty() {
            return self.clone();
        }
        let ml = miter_limit.max(2.0);
        let inflated = inflate_paths_64(
            &self.paths,
            distance * CLIPPER_SCALE,
            JoinType::Miter,
            EndType::Polygon,
            ml,
            0.0,
        );
        Self {
            paths: clean_paths(union_64(&self.paths, &inflated, FillRule::NonZero)),
        }
    }

    pub fn shrunk(&self, distance: f64, miter_limit: f64) -> Self {
        if distance <= 0.0 || self.is_empty() {
            return self.clone();
        }
        let ml = miter_limit.max(2.0);
        let deflated = inflate_paths_64(
            &self.paths,
            -distance * CLIPPER_SCALE,
            JoinType::Miter,
            EndType::Polygon,
            ml,
            0.0,
        );
        Self {
            paths: clean_paths(union_subjects_64(&deflated, FillRule::NonZero)),
        }
    }

    pub fn contains(&self, point: Point2D) -> bool {
        if self.paths.is_empty() {
            return false;
        }
        let pt = to_c64(point);
        let mut nesting = 0i32;
        for path in &self.paths {
            match point_in_polygon(pt, path) {
                PointInPolygonResult::IsOn => return true,
                PointInPolygonResult::IsInside => {
                    nesting += if area(path) >= 0.0 { 1 } else { -1 };
                }
                PointInPolygonResult::IsOutside => {}
            }
        }
        nesting > 0
    }
}
