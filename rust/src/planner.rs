//! Ökmen Algorithm by Batuhan Ökmen: obstacle-aware UAV survey planning
//! (Visibility Graph + Dijkstra + 2-Opt + Auto-Angle). See `ALGORITHM.md` in the repository.
//! Base grid generation is ported from QGroundControl's `SurveyComplexItem`.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::PI;

use crate::area2d::{signed_polygon_area, Area2D};
use crate::geo::{geo_at_distance_and_azimuth, geo_azimuth, geo_distance, LocalProjection};
use crate::types::{
    BatteryMissionPart, BatterySplitResult, CameraFootprint, CameraFootprintOptions, CameraPreset,
    CoordType, EntryLocation, GeoPoint, Line2D, MissionInput, Obstacle, OptimizationResult,
    OptimizeOptions, PlanResult, PlanStats, PlannedWaypoint, Point2D, SimulationLeg,
    SimulationPoint, SimulationSample, SimulationTrack, SurveyOptions, TransectPoint, CIRCLE_SIDES,
    GEOMETRY_TOLERANCE, MAX_TRANSECT_COUNT, ROUTING_TOLERANCE,
};

const DEG_TO_RAD: f64 = PI / 180.0;
const RAD_TO_DEG: f64 = 180.0 / PI;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoverageSegment {
    pub coverage: Line2D,
    pub flight: Line2D,
}

fn pt_dist(a: Point2D, b: Point2D) -> f64 {
    (b.x - a.x).hypot(b.y - a.y)
}

fn pt_dot(a: Point2D, b: Point2D) -> f64 {
    a.x * b.x + a.y * b.y
}

fn pt_cross(a: Point2D, b: Point2D) -> f64 {
    a.x * b.y - a.y * b.x
}

fn line_len(l: Line2D) -> f64 {
    pt_dist(l.a, l.b)
}

fn line_point_at(l: Line2D, t: f64) -> Point2D {
    Point2D::new(l.a.x + (l.b.x - l.a.x) * t, l.a.y + (l.b.y - l.a.y) * t)
}

fn line_angle_deg(l: Line2D) -> f64 {
    let dx = l.b.x - l.a.x;
    let dy = l.b.y - l.a.y;
    let mut deg = (-dy).atan2(dx) * RAD_TO_DEG;
    if deg < 0.0 {
        deg += 360.0;
    }
    deg
}

fn distance_to_segment(pt: Point2D, line: Line2D) -> f64 {
    let d = line.b.sub(line.a);
    let len_sq = pt_dot(d, d);
    let t = if len_sq > 0.0 {
        (pt_dot(pt.sub(line.a), d) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    pt_dist(pt, line_point_at(line, t))
}

fn segment_intersection(l1: Line2D, l2: Line2D) -> Option<Point2D> {
    let r = l1.b.sub(l1.a);
    let s = l2.b.sub(l2.a);
    let denom = pt_cross(r, s);
    if denom.abs() < 1e-12 {
        return None;
    }
    let qp = l2.a.sub(l1.a);
    let t = pt_cross(qp, s) / denom;
    let u = pt_cross(qp, r) / denom;
    let eps = 1e-9;
    if t >= -eps && t <= 1.0 + eps && u >= -eps && u <= 1.0 + eps {
        Some(line_point_at(l1, t.clamp(0.0, 1.0)))
    } else {
        None
    }
}

fn rotate_point(pt: Point2D, origin: Point2D, angle_deg: f64) -> Point2D {
    let (sin_r, cos_r) = (DEG_TO_RAD * -angle_deg).sin_cos();
    let dx = pt.x - origin.x;
    let dy = pt.y - origin.y;
    Point2D::new(
        dx * cos_r - dy * sin_r + origin.x,
        dx * sin_r + dy * cos_r + origin.y,
    )
}

fn clamp_grid_angle_90(mut angle: f64) -> f64 {
    while angle > 90.0 {
        angle -= 180.0;
    }
    while angle < -90.0 {
        angle += 180.0;
    }
    angle
}

fn round_to(value: f64, decimals: i32) -> f64 {
    let factor = 10_f64.powi(decimals);
    (value * factor).round() / factor
}

// =========================================================================
// Boundary Inset & Per-Corner Shrink / Expand
// =========================================================================

fn offset_polygon_vertices(local_polygon: &[Point2D], total_offsets: &[f64]) -> Vec<Point2D> {
    let n = local_polygon.len();
    let sign = if signed_polygon_area(local_polygon) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let mut result = Vec::with_capacity(n);

    for i in 0..n {
        let prev_pt = local_polygon[(i + n - 1) % n];
        let curr_pt = local_polygon[i];
        let next_pt = local_polygon[(i + 1) % n];
        let e_prev = curr_pt.sub(prev_pt);
        let e_next = next_pt.sub(curr_pt);
        let l_prev = e_prev.x.hypot(e_prev.y);
        let l_next = e_next.x.hypot(e_next.y);
        let d = total_offsets.get(i).copied().unwrap_or(0.0);

        if d.abs() <= 1e-9 || l_prev < 1e-9 || l_next < 1e-9 {
            result.push(curr_pt);
            continue;
        }
        let n_prev = Point2D::new((-e_prev.y / l_prev) * sign, (e_prev.x / l_prev) * sign);
        let n_next = Point2D::new((-e_next.y / l_next) * sign, (e_next.x / l_next) * sign);
        let bx = n_prev.x + n_next.x;
        let by = n_prev.y + n_next.y;
        let denom = 1.0 + (n_prev.x * n_next.x + n_prev.y * n_next.y);

        let (mut mx, mut my) = (n_prev.x, n_prev.y);
        if denom >= 1e-4 {
            mx = bx / denom;
            my = by / denom;
            let m_len = mx.hypot(my);
            if m_len > 2.5 {
                mx = (mx / m_len) * 2.5;
                my = (my / m_len) * 2.5;
            }
        }
        result.push(Point2D::new(curr_pt.x + mx * d, curr_pt.y + my * d));
    }
    result
}

fn compute_adjusted_survey_area(
    local_polygon: &[Point2D],
    boundary_inset: f64,
    vertex_offsets: &[f64],
) -> (Area2D, Vec<Point2D>, bool) {
    let n = local_polygon.len();
    let inset = if boundary_inset.is_finite() {
        boundary_inset
    } else {
        0.0
    };
    let mut offsets = vec![0.0; n];
    let mut has_per_vertex = false;
    for (dst, &src) in offsets.iter_mut().zip(vertex_offsets.iter()) {
        if src.is_finite() {
            *dst = src;
            if src.abs() > 1e-6 {
                has_per_vertex = true;
            }
        }
    }

    if inset.abs() <= 1e-6 && !has_per_vertex {
        return (
            Area2D::from_polygon(local_polygon),
            local_polygon.to_vec(),
            false,
        );
    }

    if !has_per_vertex {
        let base_area = Area2D::from_polygon(local_polygon);
        let area = if inset > 0.0 {
            base_area.shrunk(inset, 2.5)
        } else {
            base_area.expanded(-inset, 2.0)
        };
        let uniform = vec![inset; n];
        return (area, offset_polygon_vertices(local_polygon, &uniform), true);
    }

    let total_offsets: Vec<f64> = offsets.iter().map(|&o| inset + o).collect();
    let adjusted_vertices = offset_polygon_vertices(local_polygon, &total_offsets);
    let signed_orig = signed_polygon_area(local_polygon);
    let signed_adj = signed_polygon_area(&adjusted_vertices);
    if signed_orig * signed_adj <= 0.0 || signed_adj.abs() < 1.0 {
        return (Area2D::empty(), adjusted_vertices, true);
    }

    let area = Area2D::from_oriented_ring_positive(&adjusted_vertices, signed_orig > 0.0);
    (area, adjusted_vertices, true)
}

// =========================================================================
// SurveyPathPlanner
// =========================================================================

pub struct SurveyPathPlanner {
    area: Area2D,
    edges: Vec<Line2D>,
    vertices: Vec<Point2D>,
    graph: Vec<Vec<(usize, f64)>>,
    graph_built: bool,
}

impl SurveyPathPlanner {
    pub fn new(area: Area2D) -> Self {
        let mut edges = Vec::new();
        let mut vertices = Vec::new();
        for ring in area.rings() {
            let n = ring.len();
            for i in 0..n {
                let p1 = ring[i];
                let p2 = ring[(i + 1) % n];
                if pt_dist(p1, p2) > GEOMETRY_TOLERANCE {
                    edges.push(Line2D::new(p1, p2));
                    if !vertices
                        .iter()
                        .any(|&v| pt_dist(v, p1) < GEOMETRY_TOLERANCE)
                    {
                        vertices.push(p1);
                    }
                }
            }
        }
        Self {
            area,
            edges,
            vertices,
            graph: Vec::new(),
            graph_built: false,
        }
    }

    fn contains(&self, point: Point2D) -> bool {
        if self.area.contains(point) {
            return true;
        }
        self.edges
            .iter()
            .any(|&edge| distance_to_segment(point, edge) < GEOMETRY_TOLERANCE)
    }

    pub fn clip(&self, line: Line2D) -> Vec<Line2D> {
        let mut result: Vec<Line2D> = Vec::new();
        let direction = line.b.sub(line.a);
        let length_sq = pt_dot(direction, direction);
        if length_sq < GEOMETRY_TOLERANCE * GEOMETRY_TOLERANCE {
            return result;
        }

        let mut params = vec![0.0_f64, 1.0_f64];
        let mut add_param = |pt: Point2D| {
            let t = pt_dot(pt.sub(line.a), direction) / length_sq;
            if t > 0.0 && t < 1.0 {
                params.push(t);
            }
        };

        for &edge in &self.edges {
            if let Some(hit) = segment_intersection(line, edge) {
                add_param(hit);
            } else {
                if distance_to_segment(edge.a, line) < GEOMETRY_TOLERANCE {
                    add_param(edge.a);
                }
                if distance_to_segment(edge.b, line) < GEOMETRY_TOLERANCE {
                    add_param(edge.b);
                }
            }
        }

        params.sort_by(|a, b| a.total_cmp(b));
        let param_tol = GEOMETRY_TOLERANCE / length_sq.sqrt();
        let mut unique_params = Vec::with_capacity(params.len());
        unique_params.push(params[0]);
        for &t in &params[1..] {
            if (t - *unique_params.last().unwrap()).abs() >= param_tol {
                unique_params.push(t);
            }
        }

        for i in 1..unique_params.len() {
            let mid = line_point_at(line, (unique_params[i - 1] + unique_params[i]) * 0.5);
            if self.contains(mid) {
                let part = Line2D::new(
                    line_point_at(line, unique_params[i - 1]),
                    line_point_at(line, unique_params[i]),
                );
                if let Some(last) = result.last_mut() {
                    if pt_dist(last.b, part.a) < GEOMETRY_TOLERANCE {
                        last.b = part.b;
                        continue;
                    }
                }
                result.push(part);
            }
        }
        result
    }

    fn is_clear(&self, line: Line2D) -> bool {
        if line_len(line) < GEOMETRY_TOLERANCE {
            return self.contains(line.a);
        }
        let parts = self.clip(line);
        parts.len() == 1
            && pt_dist(parts[0].a, line.a) < GEOMETRY_TOLERANCE
            && pt_dist(parts[0].b, line.b) < GEOMETRY_TOLERANCE
    }

    fn build_graph(&mut self) {
        let n = self.vertices.len();
        self.graph = vec![Vec::new(); n];
        for i in 0..n {
            let vi = self.vertices[i];
            for j in (i + 1)..n {
                let vj = self.vertices[j];
                if self.is_clear(Line2D::new(vi, vj)) {
                    let dist = pt_dist(vi, vj);
                    self.graph[i].push((j, dist));
                    self.graph[j].push((i, dist));
                }
            }
        }
        self.graph_built = true;
    }

    pub fn shortest_path(&mut self, start: Point2D, end: Point2D) -> Vec<Point2D> {
        if self.is_clear(Line2D::new(start, end)) {
            return vec![start, end];
        }
        if !self.graph_built {
            self.build_graph();
        }

        let n = self.vertices.len();
        let mut distances = vec![f64::INFINITY; n];
        let mut to_end = vec![f64::INFINITY; n];
        let mut previous = vec![None::<usize>; n];
        let mut visited = vec![false; n];

        for i in 0..n {
            let v = self.vertices[i];
            if self.is_clear(Line2D::new(start, v)) {
                distances[i] = pt_dist(start, v);
            }
            if self.is_clear(Line2D::new(v, end)) {
                to_end[i] = pt_dist(v, end);
            }
        }

        let mut best_distance = f64::INFINITY;
        let mut goal = None::<usize>;

        for _ in 0..n {
            let mut current = None::<usize>;
            for i in 0..n {
                if !visited[i] && current.map_or(true, |c| distances[i] < distances[c]) {
                    current = Some(i);
                }
            }
            let Some(cur) = current else {
                break;
            };
            if !distances[cur].is_finite() || distances[cur] >= best_distance {
                break;
            }
            visited[cur] = true;
            if distances[cur] + to_end[cur] < best_distance {
                best_distance = distances[cur] + to_end[cur];
                goal = Some(cur);
            }
            for &(nxt, cost) in &self.graph[cur] {
                let cand = distances[cur] + cost;
                if cand < distances[nxt] {
                    distances[nxt] = cand;
                    previous[nxt] = Some(cur);
                }
            }
        }

        let Some(mut idx) = goal else {
            return Vec::new();
        };
        let mut result = vec![end];
        loop {
            result.push(self.vertices[idx]);
            match previous[idx] {
                Some(prev) => idx = prev,
                None => break,
            }
        }
        result.push(start);
        result.reverse();
        result
    }

    pub fn optimize_order(&mut self, segments: &[CoverageSegment]) -> Vec<CoverageSegment> {
        self.optimize_order_with(segments, None)
    }

    /// Like [`Self::optimize_order`], but with `free_ends` the route may start and end at any segment.
    pub fn optimize_order_with(
        &mut self,
        segments: &[CoverageSegment],
        free_ends: Option<FreeEnds>,
    ) -> Vec<CoverageSegment> {
        if segments.len() < if free_ends.is_some() { 2 } else { 4 } {
            return segments.to_vec();
        }

        let mut sweeps = Vec::with_capacity(segments.len());
        let mut sweep = 0usize;
        for (i, seg) in segments.iter().enumerate() {
            if i > 0 {
                let prev_vec = segments[i - 1].coverage.b.sub(segments[i - 1].coverage.a);
                let curr_vec = seg.coverage.b.sub(seg.coverage.a);
                if pt_dot(prev_vec, curr_vec).abs()
                    < 0.5 * line_len(segments[i - 1].coverage) * line_len(seg.coverage)
                {
                    sweep += 1;
                }
            }
            sweeps.push(sweep);
        }

        let mut search = OrderSearch {
            planner: self,
            segments,
            sweeps,
            free_ends,
            cache: HashMap::new(),
        };
        let mut order = search.run((0..segments.len()).map(|i| i * 2).collect());
        if free_ends.is_some() {
            // Both flight directions of the sweep are tried, because neither end is given.
            let other = search.run((0..segments.len()).map(|i| i * 2 + 1).collect());
            if search.route_length(&other) + ROUTING_TOLERANCE < search.route_length(&order) {
                order = other;
            }
        }

        order
            .into_iter()
            .map(|idx| {
                let orig = segments[idx >> 1];
                if (idx & 1) != 0 {
                    CoverageSegment {
                        coverage: Line2D::new(orig.coverage.b, orig.coverage.a),
                        flight: Line2D::new(orig.flight.b, orig.flight.a),
                    }
                } else {
                    orig
                }
            })
            .collect()
    }
}

/// Points outside the route whose straight distance counts when the ends are free, such as Home.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FreeEnds {
    pub from: Option<Point2D>,
    pub to: Option<Point2D>,
}

const MAX_PASSES: usize = 4;
const SEARCH_WINDOW: usize = 64;
const MAX_MOVED: usize = 3;
/// The open side of the first and last segment.
const OUTSIDE: usize = usize::MAX;

/// Search state for one set of segments. Index `2i` enters segment `i` at its start, `2i + 1` at its end.
struct OrderSearch<'a> {
    planner: &'a mut SurveyPathPlanner,
    segments: &'a [CoverageSegment],
    sweeps: Vec<usize>,
    free_ends: Option<FreeEnds>,
    cache: HashMap<(usize, usize), f64>,
}

impl OrderSearch<'_> {
    fn endpoint(&self, index: usize) -> Point2D {
        let flight = self.segments[index >> 1].flight;
        if (index & 1) != 0 {
            flight.b
        } else {
            flight.a
        }
    }

    /// Distance to or from a point outside the route, or `None` between two segments.
    fn outer_leg(&self, src: usize, dst: usize) -> Option<f64> {
        let ends = self.free_ends.unwrap_or_default();
        if src == OUTSIDE {
            Some(ends.from.map_or(0.0, |p| pt_dist(p, self.endpoint(dst))))
        } else if dst == OUTSIDE {
            Some(ends.to.map_or(0.0, |p| pt_dist(self.endpoint(src), p)))
        } else {
            None
        }
    }

    fn straight(&self, src: usize, dst: usize) -> f64 {
        self.outer_leg(src, dst)
            .unwrap_or_else(|| pt_dist(self.endpoint(src), self.endpoint(dst)))
    }

    fn routed(&mut self, src: usize, dst: usize) -> f64 {
        if let Some(length) = self.outer_leg(src, dst) {
            return length;
        }
        let key = (src.min(dst), src.max(dst));
        if let Some(&cached) = self.cache.get(&key) {
            return cached;
        }
        let path = self
            .planner
            .shortest_path(self.endpoint(src), self.endpoint(dst));
        let length = if path.is_empty() {
            f64::INFINITY
        } else {
            path.windows(2).map(|w| pt_dist(w[0], w[1])).sum()
        };
        self.cache.insert(key, length);
        length
    }

    fn exit_before(order: &[usize], i: usize) -> usize {
        if i > 0 {
            order[i - 1] ^ 1
        } else {
            OUTSIDE
        }
    }

    fn entry_at(order: &[usize], i: usize) -> usize {
        order.get(i).copied().unwrap_or(OUTSIDE)
    }

    fn in_sweep(&self, index: usize, sweep: usize) -> bool {
        index != OUTSIDE && self.sweeps[index >> 1] == sweep
    }

    fn flip_run(run: &mut [usize]) {
        run.reverse();
        for index in run {
            *index ^= 1;
        }
    }

    /// Reverses runs of segments, and their directions, where that shortens the route.
    fn reverse_pass(&mut self, order: &mut [usize], open: bool) -> bool {
        let lowest = if open { 0 } else { 1 };
        let end_of_range = order.len() - if open { 0 } else { 1 };
        let mut improved = false;
        for first in lowest..end_of_range {
            let before = Self::exit_before(order, first);
            let start = order[first];
            for last in first..(first + SEARCH_WINDOW + 1).min(end_of_range) {
                if self.sweeps[order[last] >> 1] != self.sweeps[start >> 1] {
                    break;
                }
                let end = order[last] ^ 1;
                let after = Self::entry_at(order, last + 1);
                let original = self.routed(before, start) + self.routed(end, after);
                let lower_bound = self.straight(before, end) + self.straight(start, after);
                if lower_bound + ROUTING_TOLERANCE >= original
                    || self.routed(before, end) + self.routed(start, after) + ROUTING_TOLERANCE
                        >= original
                {
                    continue;
                }
                Self::flip_run(&mut order[first..=last]);
                improved = true;
                break;
            }
        }
        improved
    }

    /// Moves a short run of segments to another gap of the same sweep, either way round.
    fn try_move(&mut self, order: &mut [usize], first: usize, length: usize) -> bool {
        let past = first + length;
        let sweep = self.sweeps[order[first] >> 1];
        if past > order.len() || self.sweeps[order[past - 1] >> 1] != sweep {
            return false;
        }
        let before = Self::exit_before(order, first);
        let start = order[first];
        let end = order[past - 1] ^ 1;
        let after = Self::entry_at(order, past);
        if before == OUTSIDE && after == OUTSIDE {
            return false;
        }
        let around = self.routed(before, start) + self.routed(end, after);
        let closed = self.routed(before, after);
        if closed + ROUTING_TOLERANCE >= around {
            return false;
        }
        for gap in first.saturating_sub(SEARCH_WINDOW)..=(past + SEARCH_WINDOW).min(order.len()) {
            if gap >= first && gap <= past {
                continue;
            }
            let left = Self::exit_before(order, gap);
            let right = Self::entry_at(order, gap);
            if !self.in_sweep(left, sweep) && !self.in_sweep(right, sweep) {
                continue;
            }
            let original = around + self.routed(left, right);
            for (head, tail) in [(start, end), (end, start)] {
                if closed + self.straight(left, head) + self.straight(tail, right) + ROUTING_TOLERANCE
                    >= original
                    || closed + self.routed(left, head) + self.routed(tail, right) + ROUTING_TOLERANCE
                        >= original
                {
                    continue;
                }
                if head == end {
                    Self::flip_run(&mut order[first..past]);
                }
                if gap > first {
                    order[first..gap].rotate_left(length);
                } else {
                    order[gap..past].rotate_right(length);
                }
                return true;
            }
        }
        false
    }

    fn move_pass(&mut self, order: &mut [usize]) -> bool {
        let mut improved = false;
        for first in 0..order.len() {
            improved |= (1..=MAX_MOVED).any(|length| self.try_move(order, first, length));
        }
        improved
    }

    fn run(&mut self, mut order: Vec<usize>) -> Vec<usize> {
        for _ in 0..MAX_PASSES {
            if !self.reverse_pass(&mut order, false) {
                break;
            }
        }
        if self.free_ends.is_some() {
            for _ in 0..MAX_PASSES {
                let reversed = self.reverse_pass(&mut order, true);
                let moved = self.move_pass(&mut order);
                if !reversed && !moved {
                    break;
                }
            }
        }
        order
    }

    fn route_length(&mut self, order: &[usize]) -> f64 {
        let inner: f64 = (0..order.len())
            .map(|i| self.routed(Self::exit_before(order, i), order[i]))
            .sum();
        inner + self.routed(Self::exit_before(order, order.len()), OUTSIDE)
    }
}

// =========================================================================
// Transect Generation Helpers
// =========================================================================

fn intersect_lines_with_polygon(line_list: &[Line2D], closed_poly: &[Point2D]) -> Vec<Line2D> {
    let mut result_lines = Vec::new();
    if closed_poly.len() < 2 {
        return result_lines;
    }
    let edge_count = closed_poly.len() - 1;
    for &line in line_list {
        let mut intersections: Vec<Point2D> = Vec::new();
        for j in 0..edge_count {
            if let Some(hit) =
                segment_intersection(line, Line2D::new(closed_poly[j], closed_poly[j + 1]))
            {
                if !intersections.iter().any(|&p| pt_dist(p, hit) < 1e-7) {
                    intersections.push(hit);
                }
            }
        }
        if intersections.len() > 1 {
            let mut first_pt = intersections[0];
            let mut second_pt = intersections[1];
            let mut max_dist = 0.0;
            for a in 0..intersections.len() {
                for b in (a + 1)..intersections.len() {
                    let d = pt_dist(intersections[a], intersections[b]);
                    if d > max_dist {
                        first_pt = intersections[a];
                        second_pt = intersections[b];
                        max_dist = d;
                    }
                }
            }
            result_lines.push(Line2D::new(first_pt, second_pt));
        }
    }
    result_lines
}

fn adjust_line_direction(line_list: &[Line2D]) -> Vec<Line2D> {
    let mut result = Vec::with_capacity(line_list.len());
    let mut first_angle = 0.0;
    for (i, &line) in line_list.iter().enumerate() {
        let ang = line_angle_deg(line);
        if i == 0 {
            first_angle = ang;
        }
        let mut diff = (ang - first_angle).abs();
        if diff > 180.0 {
            diff = 360.0 - diff;
        }
        if diff > 1.0 {
            result.push(Line2D::new(line.b, line.a));
        } else {
            result.push(line);
        }
    }
    result
}

fn adjust_transects_to_entry(transects: &mut [Vec<GeoPoint>], entry_point: EntryLocation) {
    if transects.is_empty() {
        return;
    }
    let reverse_points = matches!(
        entry_point,
        EntryLocation::BottomLeft | EntryLocation::BottomRight
    );
    let reverse_transects = matches!(
        entry_point,
        EntryLocation::TopRight | EntryLocation::BottomRight
    );
    if reverse_points {
        for t in transects.iter_mut() {
            t.reverse();
        }
    }
    if reverse_transects {
        transects.reverse();
    }
}

fn optimize_transects_for_shortest_distance(
    distance_coord: GeoPoint,
    transects: &mut [Vec<GeoPoint>],
) {
    if transects.is_empty() {
        return;
    }
    let dists = [
        geo_distance(transects[0][0], distance_coord),
        geo_distance(*transects[0].last().unwrap(), distance_coord),
        geo_distance(transects.last().unwrap()[0], distance_coord),
        geo_distance(*transects.last().unwrap().last().unwrap(), distance_coord),
    ];
    let mut shortest_idx = 0usize;
    for k in 1..4 {
        if dists[k] < dists[shortest_idx] {
            shortest_idx = k;
        }
    }
    if shortest_idx > 1 {
        transects.reverse();
    }
    if (shortest_idx & 1) != 0 {
        for t in transects.iter_mut() {
            t.reverse();
        }
    }
}

fn build_exclusion_areas(
    obstacles: &[Obstacle],
    proj: &LocalProjection,
    grid_angle_deg: f64,
    clearance: f64,
) -> Area2D {
    let mut geoms = Vec::new();
    let expand_dist = clearance.max(0.0) + ROUTING_TOLERANCE;

    for obs in obstacles {
        if obs.is_inclusion() {
            continue;
        }
        match obs {
            Obstacle::Polygon(poly_obs) => {
                if poly_obs.vertices.len() < 3 {
                    continue;
                }
                let local_poly: Vec<Point2D> = poly_obs
                    .vertices
                    .iter()
                    .map(|&c| proj.to_local(c))
                    .collect();
                let poly_area = Area2D::from_polygon(&local_poly);
                if !poly_area.is_empty() {
                    geoms.push(poly_area.expanded(expand_dist, 2.0));
                }
            }
            Obstacle::Circle(circ_obs) => {
                if !circ_obs.center.lat.is_finite()
                    || !circ_obs.center.lon.is_finite()
                    || !circ_obs.radius.is_finite()
                    || circ_obs.radius <= 0.0
                {
                    continue;
                }
                let expanded_radius =
                    (circ_obs.radius + expand_dist) / (PI / CIRCLE_SIDES as f64).cos();
                let rotation = PI / CIRCLE_SIDES as f64 - grid_angle_deg * DEG_TO_RAD;
                let center_local = proj.to_local(circ_obs.center);
                let octagon: Vec<Point2D> = (0..CIRCLE_SIDES)
                    .map(|v| {
                        let theta = rotation + 2.0 * PI * v as f64 / CIRCLE_SIDES as f64;
                        Point2D::new(
                            center_local.x + theta.cos() * expanded_radius,
                            center_local.y + theta.sin() * expanded_radius,
                        )
                    })
                    .collect();
                let oct_area = Area2D::from_polygon(&octagon);
                if !oct_area.is_empty() {
                    geoms.push(oct_area);
                }
            }
        }
    }

    Area2D::union_all(&geoms)
}

fn build_single_polygon_transects(
    polygon_points: &[Point2D],
    options: &SurveyOptions,
    proj: &LocalProjection,
    refly: bool,
    existing_transects: &[Vec<TransectPoint>],
    start_target_coord: Option<GeoPoint>,
) -> Vec<Vec<TransectPoint>> {
    if polygon_points.len() < 3 {
        return Vec::new();
    }
    let mut closed_poly = polygon_points.to_vec();
    closed_poly.push(polygon_points[0]);

    let (mut min_x, mut max_x) = (polygon_points[0].x, polygon_points[0].x);
    let (mut min_y, mut max_y) = (polygon_points[0].y, polygon_points[0].y);
    for &p in polygon_points {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_y = min_y.min(p.y);
        max_y = max_y.max(p.y);
    }
    let bounding_center = Point2D::new((min_x + max_x) * 0.5, (min_y + max_y) * 0.5);
    let diagonal = (max_x - min_x).hypot(max_y - min_y);
    let max_width = diagonal * 1.5;
    if max_width <= 0.0 {
        return Vec::new();
    }

    let grid_angle = clamp_grid_angle_90(options.grid_angle) + if refly { 90.0 } else { 0.0 };
    let mut grid_spacing = options.spacing;
    let half_w = max_width * 0.5;
    let mut line_list = Vec::new();

    if !grid_spacing.is_finite() || grid_spacing <= 0.0 {
        line_list.push(Line2D::new(
            rotate_point(
                Point2D::new(bounding_center.x, bounding_center.y - half_w),
                bounding_center,
                grid_angle,
            ),
            rotate_point(
                Point2D::new(bounding_center.x, bounding_center.y + half_w),
                bounding_center,
                grid_angle,
            ),
        ));
    } else {
        grid_spacing = grid_spacing.max(diagonal / MAX_TRANSECT_COUNT as f64);
        let mut transect_x = bounding_center.x - half_w;
        let transect_x_max = transect_x + max_width;
        while transect_x < transect_x_max {
            line_list.push(Line2D::new(
                rotate_point(
                    Point2D::new(transect_x, bounding_center.y - half_w),
                    bounding_center,
                    grid_angle,
                ),
                rotate_point(
                    Point2D::new(transect_x, bounding_center.y + half_w),
                    bounding_center,
                    grid_angle,
                ),
            ));
            transect_x += grid_spacing;
        }
    }

    let mut intersect_lines = intersect_lines_with_polygon(&line_list, &closed_poly);
    if intersect_lines.len() < 2 && !line_list.is_empty() {
        let first_line = line_list[0];
        let line_center = line_point_at(first_line, 0.5);
        let offset = bounding_center.sub(line_center);
        let center_line = Line2D::new(first_line.a.add(offset), first_line.b.add(offset));
        intersect_lines = intersect_lines_with_polygon(&[center_line], &closed_poly);
    }

    let result_lines = adjust_line_direction(&intersect_lines);
    let mut transects: Vec<Vec<GeoPoint>> = result_lines
        .into_iter()
        .map(|l| vec![proj.to_geo(l.a), proj.to_geo(l.b)])
        .collect();

    if !refly {
        if let Some(target) = start_target_coord {
            optimize_transects_for_shortest_distance(target, &mut transects);
        } else {
            adjust_transects_to_entry(&mut transects, options.entry_point);
        }
    } else {
        adjust_transects_to_entry(&mut transects, options.entry_point);
        if let Some(last_t) = existing_transects.last() {
            if let Some(last_pt) = last_t.last() {
                optimize_transects_for_shortest_distance(last_pt.coord, &mut transects);
            }
        }
    }

    if options.fly_alternate_transects {
        let mut alt = Vec::with_capacity(transects.len());
        for i in (0..transects.len()).step_by(2) {
            alt.push(transects[i].clone());
        }
        for i in (1..transects.len()).rev() {
            if (i & 1) == 1 {
                alt.push(transects[i].clone());
            }
        }
        transects = alt;
    }

    let mut reverse_vertices = false;
    for t in &mut transects {
        if reverse_vertices {
            t.reverse();
        }
        reverse_vertices = !reverse_vertices;
    }

    let turnaround = options.turnaround_distance.max(0.0);
    let trigger_dist = options.trigger_distance.max(0.0);
    let mut built = Vec::with_capacity(transects.len());

    for t in transects {
        if t.len() < 2 {
            continue;
        }
        let (entry, exit_pt) = (t[0], t[1]);
        let mut item = Vec::new();
        if turnaround > 0.0 {
            let az = geo_azimuth(entry, exit_pt);
            item.push(TransectPoint {
                coord: geo_at_distance_and_azimuth(entry, -turnaround, az),
                coord_type: CoordType::Turnaround,
            });
        }
        item.push(TransectPoint {
            coord: entry,
            coord_type: CoordType::SurveyEntry,
        });
        if options.hover_and_capture && trigger_dist > 0.0 {
            let seg_len = geo_distance(entry, exit_pt);
            let az = geo_azimuth(entry, exit_pt);
            let mut d = trigger_dist;
            while d < seg_len {
                item.push(TransectPoint {
                    coord: geo_at_distance_and_azimuth(entry, d, az),
                    coord_type: CoordType::InteriorHoverTrigger,
                });
                d += trigger_dist;
            }
        }
        item.push(TransectPoint {
            coord: exit_pt,
            coord_type: CoordType::SurveyExit,
        });
        if turnaround > 0.0 {
            let az = geo_azimuth(exit_pt, entry);
            item.push(TransectPoint {
                coord: geo_at_distance_and_azimuth(exit_pt, -turnaround, az),
                coord_type: CoordType::Turnaround,
            });
        }
        built.push(item);
    }
    built
}

fn find_coord_by_type(transect: &[TransectPoint], target: CoordType) -> Option<GeoPoint> {
    transect
        .iter()
        .find(|tp| tp.coord_type == target)
        .map(|tp| tp.coord)
}

fn plan_survey_single(
    raw_poly: &[GeoPoint],
    obs_list: &[Obstacle],
    opts: &SurveyOptions,
) -> PlanResult {
    if raw_poly.len() < 3 {
        return PlanResult {
            ok: false,
            error_code: "minVertices".to_string(),
            error: "Survey polygon must contain at least 3 vertices.".to_string(),
            ..PlanResult::default()
        };
    }

    let origin = raw_poly[0];
    let proj = LocalProjection::new(origin);
    let local_raw_poly: Vec<Point2D> = raw_poly.iter().map(|&c| proj.to_local(c)).collect();
    let raw_survey_area_sqm = Area2D::from_polygon(&local_raw_poly).total_area_sq_meters();

    let (survey_area, adjusted_vertices, is_adjusted) =
        compute_adjusted_survey_area(&local_raw_poly, opts.boundary_inset, &opts.vertex_offsets);

    let outer_rings_local = survey_area.outer_rings();
    let effective_survey_rings: Vec<Vec<GeoPoint>> = outer_rings_local
        .iter()
        .map(|ring| ring.iter().map(|&pt| proj.to_geo(pt)).collect())
        .collect();
    let adjusted_vertices_geo: Vec<GeoPoint> = adjusted_vertices
        .iter()
        .map(|&pt| proj.to_geo(pt))
        .collect();
    let valid_start_idx = opts.start_vertex_index.filter(|&idx| idx < raw_poly.len());

    if survey_area.is_empty() || effective_survey_rings.is_empty() {
        return PlanResult {
            ok: false,
            error_code: "insetCollapsed".to_string(),
            error: "Boundary inset collapsed the survey area to zero.".to_string(),
            adjusted_vertices: adjusted_vertices_geo,
            boundary_adjusted: is_adjusted,
            start_vertex_index: valid_start_idx,
            ..PlanResult::default()
        };
    }

    let effective_local_poly: &[Point2D] = if is_adjusted && !outer_rings_local.is_empty() {
        outer_rings_local
            .iter()
            .max_by(|a, b| {
                signed_polygon_area(a)
                    .abs()
                    .total_cmp(&signed_polygon_area(b).abs())
            })
            .map(|r| r.as_slice())
            .unwrap_or(&local_raw_poly)
    } else {
        &local_raw_poly
    };

    let start_target_coord = valid_start_idx.map(|idx| {
        if is_adjusted {
            adjusted_vertices_geo[idx]
        } else {
            raw_poly[idx]
        }
    });

    // Phase 1: Base grid transects (+ optional 90-degree refly)
    let mut transects =
        build_single_polygon_transects(effective_local_poly, opts, &proj, false, &[], start_target_coord);
    if opts.refly_90_degrees && !transects.is_empty() {
        let refly = build_single_polygon_transects(
            effective_local_poly,
            opts,
            &proj,
            true,
            &transects,
            None,
        );
        transects.extend(refly);
    }

    let active_exclusions: Vec<Obstacle> = obs_list
        .iter()
        .filter(|o| !o.is_inclusion())
        .cloned()
        .collect();

    let turnaround = opts.turnaround_distance.max(0.0);
    let flight_area = survey_area.expanded(turnaround, 2.0);
    let obstacle_area = if active_exclusions.is_empty() {
        Area2D::empty()
    } else {
        build_exclusion_areas(&active_exclusions, &proj, opts.grid_angle, opts.clearance)
    };
    let expanded_obstacle_rings: Vec<Vec<GeoPoint>> = obstacle_area
        .rings()
        .iter()
        .map(|ring| ring.iter().map(|&pt| proj.to_geo(pt)).collect())
        .collect();

    let mut obstacle_avoidance_active = false;
    let mut obstacle_error = String::new();
    let mut obstacle_error_code = String::new();
    let mut transition_distance = 0.0;
    let mut unoptimized_distance = None::<f64>;

    // Phase 2: Clip transects & connect segments via Visibility Graph + Dijkstra + bounded 2-opt
    if !transects.is_empty() && !obstacle_area.is_empty() && obstacle_area.intersects(&flight_area) {
        obstacle_avoidance_active = true;
        let coverage_area = survey_area.subtracted(&obstacle_area);
        let routing_area = flight_area.subtracted(&obstacle_area);
        let coverage_planner = SurveyPathPlanner::new(coverage_area);
        let mut routing_planner = SurveyPathPlanner::new(routing_area);

        let mut segments: Vec<CoverageSegment> = Vec::new();
        'outer: for transect in &transects {
            let (Some(entry), Some(exit_pt)) = (
                find_coord_by_type(transect, CoordType::SurveyEntry),
                find_coord_by_type(transect, CoordType::SurveyExit),
            ) else {
                continue;
            };
            let clipped =
                coverage_planner.clip(Line2D::new(proj.to_local(entry), proj.to_local(exit_pt)));
            for coverage in clipped {
                let mut flight = coverage;
                if turnaround > 0.0 {
                    let cov_len = line_len(coverage);
                    if cov_len > GEOMETRY_TOLERANCE {
                        let ext = coverage.b.sub(coverage.a).scale(turnaround / cov_len);
                        let before = routing_planner.clip(Line2D::new(coverage.a.sub(ext), coverage.a));
                        if let Some(last) = before.last() {
                            if pt_dist(last.b, coverage.a) < GEOMETRY_TOLERANCE {
                                flight.a = last.a;
                            }
                        }
                        let after = routing_planner.clip(Line2D::new(coverage.b, coverage.b.add(ext)));
                        if let Some(first) = after.first() {
                            if pt_dist(first.a, coverage.b) < GEOMETRY_TOLERANCE {
                                flight.b = first.b;
                            }
                        }
                    }
                }
                segments.push(CoverageSegment { coverage, flight });
                if segments.len() > MAX_TRANSECT_COUNT {
                    obstacle_error_code = "tooManySegments".to_string();
                    obstacle_error =
                        "Obstacle clipping generated too many transect segments.".to_string();
                    transects.clear();
                    break 'outer;
                }
            }
        }

        if obstacle_error.is_empty() {
            // A pinned start corner keeps the start, so it switches free endpoints off.
            let free_ends = (opts.free_endpoints && valid_start_idx.is_none()).then(|| {
                let home = opts.home_position.map(|h| proj.to_local(h));
                FreeEnds {
                    from: home.filter(|_| opts.route_approach),
                    to: home.filter(|_| opts.route_return),
                }
            });
            let fewest = if free_ends.is_some() { 2 } else { 4 };
            if !opts.fly_alternate_transects
                && opts.optimize_order
                && segments.len() >= fewest
            {
                let mut raw_dist = 0.0;
                let mut prev_end = None::<Point2D>;
                let mut raw_valid = true;
                for seg in &segments {
                    if let Some(pe) = prev_end {
                        let p = routing_planner.shortest_path(pe, seg.flight.a);
                        if p.is_empty() {
                            raw_valid = false;
                            break;
                        }
                        raw_dist += p.windows(2).map(|w| pt_dist(w[0], w[1])).sum::<f64>();
                    }
                    raw_dist += line_len(seg.flight);
                    prev_end = Some(seg.flight.b);
                }
                if raw_valid {
                    unoptimized_distance = Some(raw_dist);
                }
                segments = routing_planner.optimize_order_with(&segments, free_ends);
            }

            let mut planned: Vec<Vec<TransectPoint>> = Vec::new();
            let mut current = None::<Point2D>;
            let trigger_dist = opts.trigger_distance.max(0.0);

            for seg in segments {
                if let (Some(last_planned), Some(cur)) = (planned.last_mut(), current) {
                    let path = routing_planner.shortest_path(cur, seg.flight.a);
                    if path.is_empty() {
                        obstacle_error_code = "noSafePath".to_string();
                        obstacle_error =
                            "No safe path found around obstacles inside the survey area."
                                .to_string();
                        transects.clear();
                        break;
                    }
                    for pt in path.iter().skip(1).take(path.len().saturating_sub(2)) {
                        last_planned.push(TransectPoint {
                            coord: proj.to_geo(*pt),
                            coord_type: CoordType::Interior,
                        });
                    }
                }

                let mut t_item = Vec::new();
                if turnaround > 0.0 {
                    t_item.push(TransectPoint {
                        coord: proj.to_geo(seg.flight.a),
                        coord_type: CoordType::Turnaround,
                    });
                }
                let entry_geo = proj.to_geo(seg.coverage.a);
                let exit_geo = proj.to_geo(seg.coverage.b);
                t_item.push(TransectPoint {
                    coord: entry_geo,
                    coord_type: CoordType::SurveyEntry,
                });
                if opts.hover_and_capture && trigger_dist > 0.0 {
                    let seg_len = geo_distance(entry_geo, exit_geo);
                    let az = geo_azimuth(entry_geo, exit_geo);
                    let mut d = trigger_dist;
                    while d < seg_len {
                        t_item.push(TransectPoint {
                            coord: geo_at_distance_and_azimuth(entry_geo, d, az),
                            coord_type: CoordType::InteriorHoverTrigger,
                        });
                        d += trigger_dist;
                    }
                }
                t_item.push(TransectPoint {
                    coord: exit_geo,
                    coord_type: CoordType::SurveyExit,
                });
                if turnaround > 0.0 {
                    t_item.push(TransectPoint {
                        coord: proj.to_geo(seg.flight.b),
                        coord_type: CoordType::Turnaround,
                    });
                }
                planned.push(t_item);
                current = Some(seg.flight.b);
            }

            if obstacle_error.is_empty() {
                if planned.is_empty() {
                    obstacle_error_code = "noAreaLeft".to_string();
                    obstacle_error =
                        "No traversable survey area remains after applying obstacles.".to_string();
                }
                transects = planned;
            }
        }
    }

    // Phase 3: Approach & Departure (RTL) transitions
    let mut approach_points = Vec::new();
    let mut departure_points = Vec::new();
    if obstacle_error.is_empty() && !transects.is_empty() && (opts.route_approach || opts.route_return) {
        if let Some(home) = opts.home_position {
            let survey_entry = transects.first().unwrap().first().unwrap().coord;
            let survey_exit = transects.last().unwrap().last().unwrap().coord;

            if let Some(ob) = obstacle_area.bounding_rect() {
                let (mut min_x, mut min_y, mut max_x, mut max_y) =
                    (ob.min_x, ob.min_y, ob.max_x, ob.max_y);
                for coord in [home, survey_entry, survey_exit] {
                    let lp = proj.to_local(coord);
                    min_x = min_x.min(lp.x);
                    max_x = max_x.max(lp.x);
                    min_y = min_y.min(lp.y);
                    max_y = max_y.max(lp.y);
                }
                let margin = opts.clearance.max(0.0) + ROUTING_TOLERANCE;
                let trans_area = Area2D::from_rect(
                    min_x - margin,
                    min_y - margin,
                    max_x + margin,
                    max_y + margin,
                )
                .subtracted(&obstacle_area);
                let mut trans_planner = SurveyPathPlanner::new(trans_area);

                let approach = if opts.route_approach {
                    trans_planner.shortest_path(proj.to_local(home), proj.to_local(survey_entry))
                } else {
                    Vec::new()
                };
                let departure = if opts.route_return {
                    trans_planner.shortest_path(proj.to_local(survey_exit), proj.to_local(home))
                } else {
                    Vec::new()
                };

                if (opts.route_approach && approach.is_empty())
                    || (opts.route_return && departure.is_empty())
                {
                    obstacle_error_code = "noTransitionPath".to_string();
                    obstacle_error =
                        "No safe approach or return path around obstacles from Home.".to_string();
                    transects.clear();
                } else {
                    if approach.len() > 2 {
                        obstacle_avoidance_active = true;
                        for pt in approach[1..(approach.len() - 1)].iter().rev() {
                            let coord = proj.to_geo(*pt);
                            transition_distance +=
                                geo_distance(coord, transects[0][0].coord);
                            transects[0].insert(
                                0,
                                TransectPoint {
                                    coord,
                                    coord_type: CoordType::Interior,
                                },
                            );
                        }
                    }
                    if approach.len() >= 2 {
                        approach_points = approach.iter().map(|&p| proj.to_geo(p)).collect();
                    }
                    if departure.len() > 2 {
                        obstacle_avoidance_active = true;
                        for pt in &departure[1..] {
                            let coord = proj.to_geo(*pt);
                            transition_distance +=
                                geo_distance(coord, transects.last().unwrap().last().unwrap().coord);
                            transects.last_mut().unwrap().push(TransectPoint {
                                coord,
                                coord_type: CoordType::Interior,
                            });
                        }
                    }
                    if departure.len() >= 2 {
                        departure_points = departure.iter().map(|&p| proj.to_geo(p)).collect();
                    }
                }
            } else {
                if opts.route_approach {
                    approach_points = vec![home, survey_entry];
                }
                if opts.route_return {
                    departure_points = vec![survey_exit, home];
                }
            }
        }
    }

    if !obstacle_error.is_empty() {
        return PlanResult {
            ok: false,
            error: obstacle_error,
            error_code: obstacle_error_code,
            obstacle_avoidance_active,
            expanded_obstacle_rings,
            effective_survey_rings,
            adjusted_vertices: adjusted_vertices_geo,
            boundary_adjusted: is_adjusted,
            start_vertex_index: valid_start_idx,
            ..PlanResult::default()
        };
    }

    // Flatten into ordered waypoints & coverage/transit segments
    let mut waypoints: Vec<PlannedWaypoint> = Vec::new();
    let mut coverage_segments = Vec::new();
    let mut transit_segments = Vec::new();
    let mut total_distance = 0.0;
    let mut coverage_distance = 0.0;
    let mut transit_distance = 0.0;
    let mut capture_stops = 0usize;
    let mut seq = 1usize;

    for (t_idx, transect) in transects.iter().enumerate() {
        let mut in_coverage = false;
        for &tp in transect {
            if let Some(prev) = waypoints.last() {
                let seg_dist = geo_distance(prev.coord, tp.coord);
                if seg_dist < 1e-4 && prev.coord_type == tp.coord_type {
                    continue;
                }
                total_distance += seg_dist;
                if in_coverage
                    && matches!(
                        tp.coord_type,
                        CoordType::SurveyExit | CoordType::InteriorHoverTrigger
                    )
                {
                    coverage_distance += seg_dist;
                    coverage_segments.push((prev.coord, tp.coord));
                } else {
                    transit_distance += seg_dist;
                    transit_segments.push((prev.coord, tp.coord));
                }
            }

            match tp.coord_type {
                CoordType::SurveyEntry => {
                    in_coverage = true;
                    capture_stops += 1;
                }
                CoordType::InteriorHoverTrigger => {
                    capture_stops += 1;
                }
                CoordType::SurveyExit => {
                    in_coverage = false;
                    capture_stops += 1;
                }
                _ => {}
            }

            waypoints.push(PlannedWaypoint {
                seq,
                coord: tp.coord,
                coord_type: tp.coord_type,
                transect_index: t_idx,
                altitude: opts.altitude,
            });
            seq += 1;
        }
    }

    let trigger_dist = opts.trigger_distance.max(0.0);
    let mut camera_shots = 0usize;
    if trigger_dist > 0.0 {
        if opts.hover_and_capture {
            camera_shots = capture_stops;
        } else {
            for t in &transects {
                if let (Some(entry), Some(exit_pt)) = (
                    find_coord_by_type(t, CoordType::SurveyEntry),
                    find_coord_by_type(t, CoordType::SurveyExit),
                ) {
                    camera_shots += (geo_distance(entry, exit_pt) / trigger_dist).ceil() as usize;
                }
            }
        }
    }

    // Include outer Home -> first WP and last WP -> Home legs for exact simulation parity
    let mut home_approach_extra = 0.0;
    let mut home_return_extra = 0.0;
    if let (Some(home_pt), Some(first_wp), Some(last_wp)) =
        (opts.home_position, waypoints.first(), waypoints.last())
    {
        if opts.route_approach {
            let d_start = geo_distance(home_pt, first_wp.coord);
            if d_start > 0.05 {
                home_approach_extra = d_start;
            }
        }
        if opts.route_return {
            let d_end = geo_distance(last_wp.coord, home_pt);
            if d_end > 0.05 {
                home_return_extra = d_end;
            }
        }
    }

    let home_transition_extra = home_approach_extra + home_return_extra;
    total_distance += home_transition_extra;
    transit_distance += home_transition_extra;
    transition_distance += home_transition_extra;

    let hover_delay_seconds = if opts.hover_and_capture {
        capture_stops as f64
    } else {
        0.0
    };
    let speed = if opts.speed > 0.0 {
        opts.speed.max(0.5)
    } else {
        5.0
    };
    let estimated_time_seconds = total_distance / speed + hover_delay_seconds;
    let survey_area_sqm = survey_area.total_area_sq_meters();
    let effective_area_sqm = if obstacle_area.is_empty() {
        survey_area_sqm
    } else {
        survey_area
            .subtracted(&obstacle_area)
            .total_area_sq_meters()
    };

    let saved_by_2opt = match unoptimized_distance {
        Some(unopt) if unopt > (total_distance - transition_distance) + 0.1 => {
            unopt - (total_distance - transition_distance)
        }
        _ => 0.0,
    };
    let saved_by_2opt_percent = match unoptimized_distance {
        Some(unopt) if unopt > 0.0 && saved_by_2opt > 0.0 => (saved_by_2opt / unopt) * 100.0,
        _ => 0.0,
    };

    let stats = PlanStats {
        transect_count: transects.len(),
        waypoint_count: waypoints.len(),
        total_distance,
        coverage_distance,
        transit_distance,
        transition_distance,
        raw_survey_area_sqm,
        survey_area_sqm,
        effective_area_sqm,
        camera_shots,
        hover_delay_seconds,
        estimated_time_seconds,
        unoptimized_distance,
        saved_by_2opt,
        saved_by_2opt_percent,
    };

    PlanResult {
        ok: true,
        obstacle_avoidance_active,
        transects,
        waypoints,
        coverage_segments,
        transit_segments,
        approach_points,
        departure_points,
        expanded_obstacle_rings,
        effective_survey_rings,
        adjusted_vertices: adjusted_vertices_geo,
        boundary_adjusted: is_adjusted,
        start_vertex_index: valid_start_idx,
        stats: Some(stats),
        ..PlanResult::default()
    }
}

fn normalize_optimal_angle(angle: f64) -> i32 {
    let mut a = angle.round() as i32;
    while a > 90 {
        a -= 180;
    }
    while a <= -90 {
        a += 180;
    }
    if a == 0 {
        0
    } else {
        a
    }
}

fn circular_angle_diff_deg(a: f64, b: f64) -> f64 {
    let d = (normalize_optimal_angle(a) - normalize_optimal_angle(b)).abs();
    if d > 90 {
        (180 - d) as f64
    } else {
        d as f64
    }
}

fn collect_geometry_edge_angles(survey_polygon: &[GeoPoint], obstacles: &[Obstacle]) -> Vec<i32> {
    let mut angles = Vec::new();
    if survey_polygon.len() < 3 {
        return angles;
    }
    let proj = LocalProjection::new(survey_polygon[0]);

    let mut add_ring = |ring: &[GeoPoint]| {
        if ring.len() < 2 {
            return;
        }
        let local: Vec<Point2D> = ring.iter().map(|&c| proj.to_local(c)).collect();
        let n = local.len();
        for i in 0..n {
            let p1 = local[i];
            let p2 = local[(i + 1) % n];
            let dx = p2.x - p1.x;
            let dy = p2.y - p1.y;
            if dx.hypot(dy) > 1e-3 {
                let parallel = normalize_optimal_angle(dx.atan2(dy) * RAD_TO_DEG);
                let perp = normalize_optimal_angle((parallel + 90) as f64);
                angles.push(parallel);
                angles.push(perp);
            }
        }
    };

    add_ring(survey_polygon);
    for obs in obstacles {
        if !obs.is_inclusion() {
            if let Obstacle::Polygon(poly_obs) = obs {
                if poly_obs.vertices.len() >= 3 {
                    add_ring(&poly_obs.vertices);
                }
            }
        }
    }
    angles
}

struct CandidateRecord {
    angle: i32,
    entry: EntryLocation,
    opts: SurveyOptions,
    result: PlanResult,
}

fn candidate_sort_key(rec: &CandidateRecord) -> (i64, i64, usize, i32) {
    let s = rec.result.stats.as_ref().unwrap();
    (
        (s.total_distance * 10_000.0).round() as i64,
        (s.transit_distance * 10_000.0).round() as i64,
        s.waypoint_count,
        rec.angle.abs(),
    )
}

fn compute_min_coverage_threshold(
    candidates: &[&CandidateRecord],
    opts: &SurveyOptions,
    min_coverage_ratio: f64,
) -> f64 {
    if candidates.is_empty() {
        return 0.0;
    }
    let ratio = min_coverage_ratio.clamp(0.0, 1.0);
    if ratio <= 0.0 {
        return 0.0;
    }
    let peak_cov = candidates
        .iter()
        .filter_map(|r| r.result.stats.as_ref().map(|s| s.coverage_distance))
        .fold(0.0_f64, f64::max);
    if peak_cov <= 0.0 {
        return 0.0;
    }
    let eff_area = candidates[0]
        .result
        .stats
        .as_ref()
        .map_or(0.0, |s| s.effective_area_sqm);
    let spacing = if opts.spacing > 0.0 {
        opts.spacing.max(1e-3)
    } else {
        20.0
    };
    let refly_factor = if opts.refly_90_degrees { 2.0 } else { 1.0 };
    let expected_cov = if eff_area > 0.0 {
        (eff_area / spacing) * refly_factor
    } else {
        peak_cov
    };
    let ref_cov = peak_cov.min(if expected_cov > 0.0 {
        expected_cov
    } else {
        peak_cov
    });
    ref_cov * ratio - 1e-6
}

fn select_coverage_qualified<'a>(
    candidates: &[&'a CandidateRecord],
    opts: &SurveyOptions,
    min_coverage_ratio: f64,
) -> Vec<&'a CandidateRecord> {
    if candidates.is_empty() {
        return Vec::new();
    }
    let min_cov = compute_min_coverage_threshold(candidates, opts, min_coverage_ratio);
    if min_cov <= 0.0 {
        return candidates.to_vec();
    }
    let qualified: Vec<&CandidateRecord> = candidates
        .iter()
        .copied()
        .filter(|r| {
            r.result
                .stats
                .as_ref()
                .map_or(false, |s| s.coverage_distance >= min_cov)
        })
        .collect();
    if qualified.is_empty() {
        candidates.to_vec()
    } else {
        qualified
    }
}

pub fn plan_survey(
    survey_polygon: &[GeoPoint],
    obstacles: &[Obstacle],
    options: &SurveyOptions,
) -> PlanResult {
    if options.auto_optimize {
        let opt_opts = OptimizeOptions {
            min_coverage_ratio: options.min_coverage_ratio,
            ..OptimizeOptions::default()
        };
        return optimize_survey(survey_polygon, obstacles, options, &opt_opts).result;
    }
    plan_survey_single(survey_polygon, obstacles, options)
}

pub fn plan_mission(mission: &MissionInput) -> PlanResult {
    plan_survey(
        &mission.survey_polygon,
        &mission.obstacles,
        &mission.options,
    )
}

pub fn optimize_survey(
    survey_polygon: &[GeoPoint],
    obstacles: &[Obstacle],
    options: &SurveyOptions,
    opt_options: &OptimizeOptions,
) -> OptimizationResult {
    let c_step = opt_options.coarse_step.max(1);
    let f_rad = opt_options.fine_radius.max(0);
    let f_step = opt_options.fine_step.max(1);
    let min_cov_ratio = opt_options.min_coverage_ratio;

    let mut base_single_opts = options.clone();
    base_single_opts.auto_optimize = false;

    let mut effective_opts = base_single_opts.clone();
    if opt_options.clear_start_vertex {
        effective_opts.start_vertex_index = None;
    }
    effective_opts.optimize_order = true;

    let baseline = plan_survey_single(survey_polygon, obstacles, &base_single_opts);
    let baseline_dist = baseline
        .stats
        .as_ref()
        .filter(|s| baseline.ok && s.transect_count > 0)
        .map(|s| s.total_distance);
    let default_entry = EntryLocation::from_index(effective_opts.entry_point as i32);

    if survey_polygon.len() < 3 {
        return OptimizationResult {
            ok: false,
            result: baseline,
            best_angle: normalize_optimal_angle(options.grid_angle) as f64,
            best_entry_point: default_entry,
            best_options: effective_opts,
            baseline_distance: None,
            improvement_meters: 0.0,
            improvement_percent: 0.0,
            evaluated_candidates: 1,
        };
    }

    let mut eval_cache: BTreeMap<(i32, i32), CandidateRecord> = BTreeMap::new();
    let mut valid_keys: Vec<(i32, i32)> = Vec::new();

    fn evaluate_candidate(
        survey_polygon: &[GeoPoint],
        obstacles: &[Obstacle],
        effective_opts: &SurveyOptions,
        eval_cache: &mut BTreeMap<(i32, i32), CandidateRecord>,
        valid_keys: &mut Vec<(i32, i32)>,
        angle_deg: f64,
        entry_int: i32,
    ) {
        let norm_angle = normalize_optimal_angle(angle_deg);
        let norm_entry = EntryLocation::from_index(entry_int);
        let key = (norm_angle, norm_entry as i32);
        if eval_cache.contains_key(&key) {
            return;
        }
        let mut cand_opts = effective_opts.clone();
        cand_opts.grid_angle = norm_angle as f64;
        cand_opts.entry_point = norm_entry;
        cand_opts.auto_optimize = false;
        let res = plan_survey_single(survey_polygon, obstacles, &cand_opts);
        let is_valid = res.ok
            && res
                .stats
                .as_ref()
                .map_or(false, |s| s.transect_count > 0 && s.coverage_distance > 0.0);
        eval_cache.insert(
            key,
            CandidateRecord {
                angle: norm_angle,
                entry: norm_entry,
                opts: cand_opts,
                result: res,
            },
        );
        if is_valid {
            valid_keys.push(key);
        }
    }

    // Phase 1: Coarse angle sweep + survey & obstacle edge directions
    let mut coarse_set: BTreeSet<i32> = BTreeSet::new();
    coarse_set.insert(normalize_optimal_angle(options.grid_angle));
    coarse_set.insert(0);
    coarse_set.insert(90);
    let mut a = -90 + c_step;
    while a <= 90 {
        coarse_set.insert(normalize_optimal_angle(a as f64));
        a += c_step;
    }
    for edge_ang in collect_geometry_edge_angles(survey_polygon, obstacles) {
        coarse_set.insert(edge_ang);
    }
    for ang in coarse_set {
        evaluate_candidate(
            survey_polygon,
            obstacles,
            &effective_opts,
            &mut eval_cache,
            &mut valid_keys,
            ang as f64,
            default_entry as i32,
        );
    }

    // Phase 2: Fine 1-degree refinement around top 2 distinct coverage-qualified coarse winners
    if !valid_keys.is_empty() && f_rad > 0 {
        let centers = {
            let valid_refs: Vec<&CandidateRecord> = valid_keys
                .iter()
                .map(|k| eval_cache.get(k).unwrap())
                .collect();
            let mut sorted_coarse =
                select_coverage_qualified(&valid_refs, &effective_opts, min_cov_ratio);
            sorted_coarse.sort_by_key(|r| candidate_sort_key(r));
            let mut cs = vec![sorted_coarse[0].angle];
            for rec in sorted_coarse.iter().skip(1) {
                if cs.len() >= 2 {
                    break;
                }
                if circular_angle_diff_deg(rec.angle as f64, cs[0] as f64) >= 5.0 {
                    cs.push(rec.angle);
                }
            }
            cs
        };
        for (idx, center) in centers.into_iter().enumerate() {
            let rad = if idx == 0 { f_rad } else { f_rad.min(4) };
            let mut d = -rad;
            while d <= rad {
                evaluate_candidate(
                    survey_polygon,
                    obstacles,
                    &effective_opts,
                    &mut eval_cache,
                    &mut valid_keys,
                    (center + d) as f64,
                    default_entry as i32,
                );
                d += f_step;
            }
        }
    }

    // Phase 3: Entry corner refinement
    let has_valid_start = effective_opts
        .start_vertex_index
        .map_or(false, |idx| idx < survey_polygon.len());
    let home_controls_entry =
        effective_opts.home_position.is_some() && effective_opts.route_approach;
    if opt_options.optimize_entry
        && !has_valid_start
        && !home_controls_entry
        && !valid_keys.is_empty()
    {
        let top_angles = {
            let valid_refs: Vec<&CandidateRecord> = valid_keys
                .iter()
                .map(|k| eval_cache.get(k).unwrap())
                .collect();
            let mut sorted_refined =
                select_coverage_qualified(&valid_refs, &effective_opts, min_cov_ratio);
            sorted_refined.sort_by_key(|r| candidate_sort_key(r));
            let mut angles = Vec::new();
            for rec in sorted_refined {
                if !angles.contains(&rec.angle) {
                    angles.push(rec.angle);
                    if angles.len() >= 2 {
                        break;
                    }
                }
            }
            angles
        };
        for ang in top_angles {
            for entry in 0..4 {
                evaluate_candidate(
                    survey_polygon,
                    obstacles,
                    &effective_opts,
                    &mut eval_cache,
                    &mut valid_keys,
                    ang as f64,
                    entry,
                );
            }
        }
    }

    if valid_keys.is_empty() {
        return OptimizationResult {
            ok: false,
            result: baseline,
            best_angle: normalize_optimal_angle(options.grid_angle) as f64,
            best_entry_point: default_entry,
            best_options: effective_opts,
            baseline_distance: baseline_dist,
            improvement_meters: 0.0,
            improvement_percent: 0.0,
            evaluated_candidates: eval_cache.len(),
        };
    }

    let valid_refs: Vec<&CandidateRecord> = valid_keys
        .iter()
        .map(|k| eval_cache.get(k).unwrap())
        .collect();
    let final_min_cov = compute_min_coverage_threshold(&valid_refs, &effective_opts, min_cov_ratio);
    let final_pool = select_coverage_qualified(&valid_refs, &effective_opts, min_cov_ratio);
    let best = final_pool
        .into_iter()
        .min_by_key(|r| candidate_sort_key(r))
        .unwrap();

    let mut best_angle = best.angle;
    let mut best_entry = best.entry;
    let mut best_opts = best.opts.clone();
    let mut best_res = best.result.clone();

    let baseline_qualifies = baseline.ok
        && !opt_options.clear_start_vertex
        && baseline
            .stats
            .as_ref()
            .map_or(false, |s| s.coverage_distance >= final_min_cov);
    if baseline_qualifies {
        if let (Some(bs), Some(rs)) = (baseline.stats.as_ref(), best_res.stats.as_ref()) {
            if bs.total_distance + 1e-4 < rs.total_distance {
                best_angle = normalize_optimal_angle(options.grid_angle);
                best_entry = default_entry;
                best_opts = base_single_opts;
                best_opts.grid_angle = best_angle as f64;
                best_res = baseline;
            }
        }
    }

    let best_dist = best_res.stats.as_ref().map_or(0.0, |s| s.total_distance);
    let improvement_meters = match baseline_dist {
        Some(bd) if bd > best_dist + 0.05 => bd - best_dist,
        _ => 0.0,
    };
    let improvement_percent = match baseline_dist {
        Some(bd) if bd > 0.0 && improvement_meters > 0.0 => (improvement_meters / bd) * 100.0,
        _ => 0.0,
    };

    best_res.auto_optimized = true;
    best_res.optimal_angle = Some(best_angle as f64);
    best_res.evaluated_candidates = eval_cache.len();
    best_opts.auto_optimize = true;

    OptimizationResult {
        ok: true,
        result: best_res,
        best_angle: best_angle as f64,
        best_entry_point: best_entry,
        best_options: best_opts,
        baseline_distance: baseline_dist,
        improvement_meters,
        improvement_percent,
        evaluated_candidates: eval_cache.len(),
    }
}

pub fn optimize_mission(
    mission: &MissionInput,
    opt_options: &OptimizeOptions,
) -> OptimizationResult {
    optimize_survey(
        &mission.survey_polygon,
        &mission.obstacles,
        &mission.options,
        opt_options,
    )
}

// =========================================================================
// Camera Overlap / GSD Calculator
// =========================================================================

pub const CAMERA_PRESETS: [CameraPreset; 5] = [
    CameraPreset {
        id: "mavic3e",
        name: "DJI Mavic 3 Enterprise (M3E)",
        sensor_width_mm: 17.3,
        sensor_height_mm: 13.0,
        focal_length_mm: 12.29,
        image_width_px: 5280,
        image_height_px: 3956,
    },
    CameraPreset {
        id: "p4rtk",
        name: "DJI Phantom 4 RTK",
        sensor_width_mm: 13.2,
        sensor_height_mm: 8.8,
        focal_length_mm: 8.8,
        image_width_px: 5472,
        image_height_px: 3648,
    },
    CameraPreset {
        id: "matrice30",
        name: "DJI Matrice 30 Wide",
        sensor_width_mm: 6.4,
        sensor_height_mm: 4.8,
        focal_length_mm: 4.5,
        image_width_px: 4000,
        image_height_px: 3000,
    },
    CameraPreset {
        id: "sony_rx1r2",
        name: "Sony RX1R II (35mm FF)",
        sensor_width_mm: 35.9,
        sensor_height_mm: 24.0,
        focal_length_mm: 35.0,
        image_width_px: 7952,
        image_height_px: 5304,
    },
    CameraPreset {
        id: "sony_a6000",
        name: "Sony A6000 (20mm APS-C)",
        sensor_width_mm: 23.5,
        sensor_height_mm: 15.6,
        focal_length_mm: 20.0,
        image_width_px: 6000,
        image_height_px: 4000,
    },
];

pub fn camera_presets() -> &'static [CameraPreset] {
    &CAMERA_PRESETS
}

pub fn compute_camera_footprint(options: &CameraFootprintOptions) -> CameraFootprint {
    let base = CAMERA_PRESETS
        .iter()
        .find(|p| p.id == options.preset)
        .unwrap_or(&CAMERA_PRESETS[0]);

    let alt = options.altitude.max(1.0);
    let sw = options
        .sensor_width_mm
        .unwrap_or(base.sensor_width_mm)
        .max(0.1);
    let sh = options
        .sensor_height_mm
        .unwrap_or(base.sensor_height_mm)
        .max(0.1);
    let fl = options
        .focal_length_mm
        .unwrap_or(base.focal_length_mm)
        .max(0.1);
    let iw = options.image_width_px.unwrap_or(base.image_width_px).max(1);
    let ih = options
        .image_height_px
        .unwrap_or(base.image_height_px)
        .max(1);
    let f_ov = options.front_overlap.clamp(0.0, 95.0);
    let s_ov = options.side_overlap.clamp(0.0, 95.0);

    let (across_sensor, along_sensor) = if options.landscape {
        (sw, sh)
    } else {
        (sh, sw)
    };
    let footprint_w = (alt * across_sensor) / fl;
    let footprint_h = (alt * along_sensor) / fl;
    let gsd_cm = ((alt * sw) / (fl * iw as f64)) * 100.0;
    let spacing_m = (footprint_w * (1.0 - s_ov / 100.0)).max(1.0);
    let trigger_m = (footprint_h * (1.0 - f_ov / 100.0)).max(1.0);

    CameraFootprint {
        preset: if options.preset.is_empty() {
            base.id.to_string()
        } else {
            options.preset.clone()
        },
        altitude: alt,
        sensor_width_mm: sw,
        sensor_height_mm: sh,
        focal_length_mm: fl,
        image_width_px: iw,
        image_height_px: ih,
        front_overlap: f_ov,
        side_overlap: s_ov,
        landscape: options.landscape,
        footprint_width_m: round_to(footprint_w, 2),
        footprint_height_m: round_to(footprint_h, 2),
        gsd_cm_per_px: round_to(gsd_cm, 2),
        spacing: round_to(spacing_m, 1),
        trigger_distance: round_to(trigger_m, 1),
    }
}

// =========================================================================
// Multi-Battery Mission Splitter
// =========================================================================

fn polyline_geo_dist(coords: &[GeoPoint]) -> f64 {
    coords.windows(2).map(|w| geo_distance(w[0], w[1])).sum()
}

struct SwapObstacleContext {
    proj: LocalProjection,
    planner: SurveyPathPlanner,
}

fn build_swap_obstacle_planner(
    survey_polygon: &[GeoPoint],
    obstacles: &[Obstacle],
    home_coord: GeoPoint,
    extra_coords: &[GeoPoint],
    clearance: f64,
) -> Option<SwapObstacleContext> {
    let valid_obs: Vec<&Obstacle> = obstacles.iter().filter(|o| !o.is_inclusion()).collect();
    if valid_obs.is_empty() || survey_polygon.len() < 3 {
        return None;
    }
    let proj = LocalProjection::new(survey_polygon[0]);
    let margin = clearance.max(0.0) + ROUTING_TOLERANCE;
    let mut expanded = Vec::new();

    for obs in valid_obs {
        match obs {
            Obstacle::Polygon(p) if p.vertices.len() >= 3 => {
                let pts: Vec<Point2D> = p.vertices.iter().map(|&c| proj.to_local(c)).collect();
                let poly = Area2D::from_polygon(&pts);
                if !poly.is_empty() {
                    expanded.push(poly.expanded(margin, 10.0));
                }
            }
            Obstacle::Circle(c) if c.radius > 0.0 => {
                let c_loc = proj.to_local(c.center);
                let r = c.radius + margin;
                let step = 2.0 * PI / CIRCLE_SIDES as f64;
                let outer_r = r / (step * 0.5).cos();
                let oct_pts: Vec<Point2D> = (0..CIRCLE_SIDES)
                    .map(|i| {
                        let ang = (i as f64 + 0.5) * step;
                        Point2D::new(c_loc.x + outer_r * ang.cos(), c_loc.y + outer_r * ang.sin())
                    })
                    .collect();
                let poly = Area2D::from_polygon(&oct_pts);
                if !poly.is_empty() {
                    expanded.push(poly);
                }
            }
            _ => {}
        }
    }

    let obstacle_area = Area2D::union_all(&expanded);
    let ob = obstacle_area.bounding_rect()?;
    let (mut min_x, mut min_y, mut max_x, mut max_y) = (ob.min_x, ob.min_y, ob.max_x, ob.max_y);
    for &c in survey_polygon
        .iter()
        .chain(extra_coords.iter())
        .chain(std::iter::once(&home_coord))
    {
        let p = proj.to_local(c);
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_y = min_y.min(p.y);
        max_y = max_y.max(p.y);
    }

    let pad = margin + 10.0;
    let free_area = Area2D::from_rect(min_x - pad, min_y - pad, max_x + pad, max_y + pad)
        .subtracted(&obstacle_area);
    if free_area.is_empty() {
        return None;
    }
    Some(SwapObstacleContext {
        proj,
        planner: SurveyPathPlanner::new(free_area),
    })
}

fn route_between_coords(
    swap_ctx: &mut Option<SwapObstacleContext>,
    from_coord: GeoPoint,
    to_coord: GeoPoint,
) -> Vec<GeoPoint> {
    if geo_distance(from_coord, to_coord) < 0.25 {
        return vec![from_coord, to_coord];
    }
    if let Some(ctx) = swap_ctx.as_mut() {
        let path = ctx
            .planner
            .shortest_path(ctx.proj.to_local(from_coord), ctx.proj.to_local(to_coord));
        if path.len() >= 2 {
            return path.into_iter().map(|p| ctx.proj.to_geo(p)).collect();
        }
    }
    vec![from_coord, to_coord]
}

pub fn split_mission_by_battery(
    result: &PlanResult,
    survey_polygon: &[GeoPoint],
    obstacles: &[Obstacle],
    options: &SurveyOptions,
    max_flight_time_sec: f64,
    reserve_percent: f64,
) -> BatterySplitResult {
    const PALETTE: [&str; 8] = [
        "#facc15", "#fb923c", "#4ade80", "#f472b6", "#a78bfa", "#34d399", "#f87171", "#60a5fa",
    ];

    let max_sec = max_flight_time_sec.max(60.0);
    let res_pct = reserve_percent.clamp(0.0, 60.0);
    let usable_sec = max_sec * (1.0 - res_pct / 100.0);

    if !result.ok || result.transects.is_empty() || result.waypoints.is_empty() {
        return BatterySplitResult {
            ok: false,
            battery_count: 0,
            max_flight_time_sec: max_sec,
            reserve_percent: res_pct,
            usable_time_sec: usable_sec,
            missions: Vec::new(),
        };
    }

    let speed = options.speed.max(0.5);
    let altitude = options.altitude.max(1.0);
    let trigger_dist = options.trigger_distance.max(0.0);
    let hover_mode = options.hover_and_capture;
    let home = options.home_position.unwrap_or(result.waypoints[0].coord);
    let use_home_legs = options.home_position.is_some();

    let sample_coords: Vec<GeoPoint> = result.waypoints.iter().map(|w| w.coord).collect();
    let mut swap_ctx = build_swap_obstacle_planner(
        survey_polygon,
        obstacles,
        home,
        &sample_coords,
        options.clearance,
    );

    let mut raw_transects = result.transects.clone();
    let count = result.approach_points.len().saturating_sub(2).min(raw_transects[0].len());
    raw_transects[0].drain(..count);

    #[derive(Clone)]
    struct TransectUnit {
        core: Vec<TransectPoint>,
        trailing: Vec<TransectPoint>,
        entry: GeoPoint,
        exit: GeoPoint,
        core_dist: f64,
        core_hover: usize,
    }

    let mut units = Vec::with_capacity(raw_transects.len());
    for tr in raw_transects {
        if tr.is_empty() {
            continue;
        }
        let last_core = tr
            .iter()
            .rposition(|tp| tp.coord_type != CoordType::Interior)
            .unwrap_or(tr.len() - 1);
        let core = tr[..=last_core].to_vec();
        let trailing = tr[(last_core + 1)..].to_vec();
        let entry = core[0].coord;
        let exit = core.last().unwrap().coord;
        let mut core_dist = 0.0;
        let mut core_hover = if hover_mode { 2usize } else { 0usize };
        for (i, tp) in core.iter().enumerate() {
            if tp.coord_type == CoordType::InteriorHoverTrigger {
                core_hover += 1;
            }
            if i > 0 {
                core_dist += geo_distance(core[i - 1].coord, tp.coord);
            }
        }
        units.push(TransectUnit {
            core,
            trailing,
            entry,
            exit,
            core_dist,
            core_hover,
        });
    }

    struct BatteryGroup {
        units: Vec<TransectUnit>,
        approach: Vec<GeoPoint>,
        ret: Vec<GeoPoint>,
    }

    let mut groups: Vec<BatteryGroup> = Vec::new();
    let mut cur_group: Vec<TransectUnit> = Vec::new();
    let mut cur_dist = 0.0;
    let mut cur_hover = 0usize;
    let mut cur_approach: Vec<GeoPoint> = Vec::new();

    for unit in units {
        if cur_group.is_empty() {
            cur_approach = route_between_coords(&mut swap_ctx, home, unit.entry);
            cur_dist = (if use_home_legs {
                polyline_geo_dist(&cur_approach)
            } else {
                0.0
            }) + unit.core_dist;
            cur_hover = unit.core_hover;
            cur_group.push(unit);
            continue;
        }

        let prev_unit = cur_group.last().unwrap();
        let mut link_coords = Vec::with_capacity(prev_unit.trailing.len() + 2);
        link_coords.push(prev_unit.exit);
        for tp in &prev_unit.trailing {
            link_coords.push(tp.coord);
        }
        link_coords.push(unit.entry);
        let link_dist = polyline_geo_dist(&link_coords);
        let ret_path = route_between_coords(&mut swap_ctx, unit.exit, home);
        let ret_dist = if use_home_legs {
            polyline_geo_dist(&ret_path)
        } else {
            0.0
        };

        let projected_dist = cur_dist + link_dist + unit.core_dist + ret_dist;
        let projected_time = projected_dist / speed + (cur_hover + unit.core_hover) as f64;

        if projected_time > usable_sec {
            let prev_exit = prev_unit.exit;
            groups.push(BatteryGroup {
                units: std::mem::take(&mut cur_group),
                approach: std::mem::take(&mut cur_approach),
                ret: route_between_coords(&mut swap_ctx, prev_exit, home),
            });
            cur_approach = route_between_coords(&mut swap_ctx, home, unit.entry);
            cur_dist = (if use_home_legs {
                polyline_geo_dist(&cur_approach)
            } else {
                0.0
            }) + unit.core_dist;
            cur_hover = unit.core_hover;
            cur_group.push(unit);
        } else {
            cur_dist += link_dist + unit.core_dist;
            cur_hover += unit.core_hover;
            cur_group.push(unit);
        }
    }

    if !cur_group.is_empty() {
        let last_exit = cur_group.last().unwrap().exit;
        groups.push(BatteryGroup {
            units: cur_group,
            approach: cur_approach,
            ret: route_between_coords(&mut swap_ctx, last_exit, home),
        });
    }

    let total_batteries = groups.len();
    let mut missions = Vec::with_capacity(total_batteries);

    for (g_idx, grp) in groups.into_iter().enumerate() {
        let approach_pts = if (use_home_legs || g_idx > 0) && grp.approach.len() > 2 {
            grp.approach[1..(grp.approach.len() - 1)].to_vec()
        } else {
            Vec::new()
        };
        let departure_pts = if (use_home_legs || g_idx + 1 < total_batteries) && grp.ret.len() > 2 {
            grp.ret[1..(grp.ret.len() - 1)].to_vec()
        } else {
            Vec::new()
        };

        let mut transects = Vec::with_capacity(grp.units.len());
        let unit_count = grp.units.len();
        for (u_idx, u) in grp.units.into_iter().enumerate() {
            let mut tr = Vec::new();
            if u_idx == 0 && !approach_pts.is_empty() {
                for &p in &approach_pts {
                    tr.push(TransectPoint {
                        coord: p,
                        coord_type: CoordType::Interior,
                    });
                }
            }
            tr.extend(u.core);
            if u_idx + 1 < unit_count && !u.trailing.is_empty() {
                tr.extend(u.trailing);
            }
            if u_idx + 1 == unit_count && !departure_pts.is_empty() {
                for &p in &departure_pts {
                    tr.push(TransectPoint {
                        coord: p,
                        coord_type: CoordType::Interior,
                    });
                }
            }
            transects.push(tr);
        }

        let mut waypoints: Vec<PlannedWaypoint> = Vec::new();
        let mut cov_segs = Vec::new();
        let mut trans_segs = Vec::new();
        let mut seq = 1usize;
        let mut total_dist = 0.0;
        let mut cov_dist = 0.0;
        let mut transit_dist = 0.0;
        let mut hover_shots = 0usize;
        let mut in_cov = false;

        for (ti, tr) in transects.iter().enumerate() {
            for &tp in tr {
                let wp = PlannedWaypoint {
                    seq,
                    coord: tp.coord,
                    coord_type: tp.coord_type,
                    transect_index: ti,
                    altitude,
                };
                seq += 1;
                if tp.coord_type == CoordType::InteriorHoverTrigger {
                    hover_shots += 1;
                }
                if let Some(prev_wp) = waypoints.last() {
                    let d = geo_distance(prev_wp.coord, wp.coord);
                    total_dist += d;
                    if in_cov {
                        cov_dist += d;
                        cov_segs.push((prev_wp.coord, wp.coord));
                    } else {
                        transit_dist += d;
                        trans_segs.push((prev_wp.coord, wp.coord));
                    }
                }
                if tp.coord_type == CoordType::SurveyEntry {
                    in_cov = true;
                } else if tp.coord_type == CoordType::SurveyExit {
                    in_cov = false;
                }
                waypoints.push(wp);
            }
        }

        let mut transition_dist = 0.0;
        if (use_home_legs || g_idx > 0) && !waypoints.is_empty() {
            let d_start = geo_distance(home, waypoints[0].coord);
            if d_start > 0.05 {
                transition_dist += d_start;
            }
        }
        if (use_home_legs || g_idx + 1 < total_batteries) && !waypoints.is_empty() {
            let d_end = geo_distance(waypoints.last().unwrap().coord, home);
            if d_end > 0.05 {
                transition_dist += d_end;
            }
        }
        total_dist += transition_dist;
        transit_dist += transition_dist;

        let hover_delay = if hover_mode {
            (hover_shots + transects.len() * 2) as f64
        } else {
            0.0
        };
        let est_time = total_dist / speed + hover_delay;
        if est_time > usable_sec + 1e-6 {
            return BatterySplitResult {
                ok: false,
                battery_count: 0,
                max_flight_time_sec: max_sec,
                reserve_percent: res_pct,
                usable_time_sec: usable_sec,
                missions: vec![],
            };
        }
        let cam_shots = if hover_mode {
            hover_shots + transects.len() * 2
        } else if trigger_dist > 0.0 {
            (cov_dist / trigger_dist).floor() as usize + transects.len()
        } else {
            0
        };

        let part_stats = PlanStats {
            transect_count: transects.len(),
            waypoint_count: waypoints.len(),
            total_distance: total_dist,
            coverage_distance: cov_dist,
            transit_distance: transit_dist,
            transition_distance: transition_dist,
            raw_survey_area_sqm: result.stats.as_ref().map_or(0.0, |s| s.raw_survey_area_sqm),
            survey_area_sqm: result.stats.as_ref().map_or(0.0, |s| s.survey_area_sqm),
            effective_area_sqm: result.stats.as_ref().map_or(0.0, |s| s.effective_area_sqm),
            camera_shots: cam_shots,
            hover_delay_seconds: hover_delay,
            estimated_time_seconds: est_time,
            unoptimized_distance: None,
            saved_by_2opt: 0.0,
            saved_by_2opt_percent: 0.0,
        };

        let part_result = PlanResult {
            ok: true,
            obstacle_avoidance_active: result.obstacle_avoidance_active,
            transects: transects.clone(),
            waypoints: waypoints.clone(),
            coverage_segments: cov_segs.clone(),
            transit_segments: trans_segs.clone(),
            approach_points: approach_pts.clone(),
            departure_points: departure_pts.clone(),
            expanded_obstacle_rings: result.expanded_obstacle_rings.clone(),
            effective_survey_rings: result.effective_survey_rings.clone(),
            adjusted_vertices: result.adjusted_vertices.clone(),
            boundary_adjusted: result.boundary_adjusted,
            start_vertex_index: result.start_vertex_index,
            auto_optimized: result.auto_optimized,
            optimal_angle: result.optimal_angle,
            evaluated_candidates: result.evaluated_candidates,
            stats: Some(part_stats),
            ..PlanResult::default()
        };

        missions.push(BatteryMissionPart {
            index: g_idx + 1,
            color: PALETTE[g_idx % PALETTE.len()].to_string(),
            home_position: home,
            result: part_result,
            transect_count: transects.len(),
            waypoint_count: waypoints.len(),
            transects,
            waypoints,
            coverage_segments: cov_segs,
            transit_segments: trans_segs,
            approach_points: approach_pts,
            departure_points: departure_pts,
            total_distance: total_dist,
            coverage_distance: cov_dist,
            estimated_time_seconds: est_time,
            camera_shots: cam_shots,
        });
    }

    BatterySplitResult {
        ok: true,
        battery_count: missions.len(),
        max_flight_time_sec: max_sec,
        reserve_percent: res_pct,
        usable_time_sec: usable_sec,
        missions,
    }
}

// =========================================================================
// Simulation Track Builder & Sampler
// =========================================================================

pub fn build_simulation_track(
    result: &PlanResult,
    options: &SurveyOptions,
) -> Option<SimulationTrack> {
    if !result.ok || result.waypoints.len() < 2 {
        return None;
    }
    let speed = if options.speed > 0.0 {
        options.speed.max(0.5)
    } else {
        6.0
    };

    let mut raw_points: Vec<(GeoPoint, String, usize, CoordType, String)> = Vec::new();
    let first_wp = result.waypoints.first().unwrap();
    let last_wp = result.waypoints.last().unwrap();

    if let Some(home) = options.home_position {
        if options.route_approach && geo_distance(home, first_wp.coord) > 0.05 {
            raw_points.push((
                home,
                "Home".to_string(),
                0,
                CoordType::Interior,
                "home-start".to_string(),
            ));
        }
    }

    let first_body = result
        .waypoints
        .iter()
        .position(|w| w.coord_type != CoordType::Interior)
        .unwrap_or(result.waypoints.len());
    let last_body = result
        .waypoints
        .iter()
        .rposition(|w| w.coord_type != CoordType::Interior);

    for (i, wp) in result.waypoints.iter().enumerate() {
        let role = if i < first_body {
            "approach-wp"
        } else if last_body.map_or(false, |lb| i > lb) {
            "return-wp"
        } else {
            "waypoint"
        };
        raw_points.push((
            wp.coord,
            format!("WP {}", wp.seq),
            wp.seq,
            wp.coord_type,
            role.to_string(),
        ));
    }

    if let Some(home) = options.home_position {
        if options.route_return && geo_distance(last_wp.coord, home) > 0.05 {
            raw_points.push((
                home,
                "Home (RTL)".to_string(),
                last_wp.seq + 1,
                CoordType::Interior,
                "home-end".to_string(),
            ));
        }
    }

    if raw_points.len() < 2 {
        return None;
    }

    let mut points: Vec<SimulationPoint> = Vec::with_capacity(raw_points.len());
    let mut legs: Vec<SimulationLeg> = Vec::with_capacity(raw_points.len() - 1);
    let mut cum_dist = 0.0;
    let mut cum_time = 0.0;
    let mut in_coverage = false;

    for (i, (coord, label, seq, ctype, role)) in raw_points.into_iter().enumerate() {
        if i == 0 {
            let hold = if options.hover_and_capture && ctype == CoordType::SurveyEntry {
                1.0
            } else {
                0.0
            };
            points.push(SimulationPoint {
                index: 0,
                coord,
                label,
                seq,
                coord_type: ctype,
                role,
                cumulative_distance: 0.0,
                arrival_time: 0.0,
                departure_time: hold,
                hold_seconds: hold,
            });
            cum_time += hold;
        } else {
            let prev = points.last().unwrap().clone();
            let dist = geo_distance(prev.coord, coord);
            let bearing = if dist > 1e-4 {
                geo_azimuth(prev.coord, coord)
            } else {
                legs.last().map_or(0.0, |l| l.bearing)
            };
            let travel_time = dist / speed;

            let phase =
                if prev.role == "home-start" || prev.role == "approach-wp" || role == "approach-wp"
                {
                    "approach"
                } else if role == "home-end" || role == "return-wp" || prev.role == "return-wp" {
                    "return"
                } else if in_coverage
                    && matches!(
                        ctype,
                        CoordType::SurveyExit | CoordType::InteriorHoverTrigger
                    )
                {
                    "coverage"
                } else if (prev.coord_type == CoordType::Turnaround
                    && ctype == CoordType::SurveyEntry)
                    || (prev.coord_type == CoordType::SurveyExit && ctype == CoordType::Turnaround)
                {
                    "turnaround"
                } else {
                    "detour"
                };

            let start_dist = cum_dist;
            let start_time = cum_time;
            cum_dist += dist;
            cum_time += travel_time;

            let is_capture = options.hover_and_capture
                && matches!(
                    ctype,
                    CoordType::SurveyEntry | CoordType::SurveyExit | CoordType::InteriorHoverTrigger
                );
            let hold = if is_capture { 1.0 } else { 0.0 };

            let node = SimulationPoint {
                index: i,
                coord,
                label,
                seq,
                coord_type: ctype,
                role,
                cumulative_distance: cum_dist,
                arrival_time: cum_time,
                departure_time: cum_time + hold,
                hold_seconds: hold,
            };
            legs.push(SimulationLeg {
                index: legs.len(),
                start: prev,
                end: node.clone(),
                distance: dist,
                bearing,
                phase: phase.to_string(),
                start_distance: start_dist,
                end_distance: cum_dist,
                start_time,
                end_time: cum_time,
            });
            points.push(node);
            cum_time += hold;
        }

        if ctype == CoordType::SurveyEntry {
            in_coverage = true;
        } else if ctype == CoordType::SurveyExit {
            in_coverage = false;
        }
    }

    Some(SimulationTrack {
        points,
        legs,
        speed,
        total_distance: cum_dist,
        total_time: cum_time,
    })
}

pub fn sample_simulation_track(
    track: &SimulationTrack,
    elapsed_seconds: f64,
) -> Option<SimulationSample> {
    if track.legs.is_empty() {
        return None;
    }
    let t_sec = elapsed_seconds.clamp(0.0, track.total_time);

    for (i, pt) in track.points.iter().enumerate() {
        if pt.hold_seconds > 0.0 && pt.arrival_time <= t_sec && t_sec < pt.departure_time {
            let leg_ref = track
                .legs
                .get(i)
                .unwrap_or_else(|| track.legs.last().unwrap());
            return Some(SimulationSample {
                coord: pt.coord,
                bearing: leg_ref.bearing,
                phase: "hover".to_string(),
                holding: true,
                leg_index: i.min(track.legs.len() - 1),
                leg: leg_ref.clone(),
                leg_progress: if i < track.legs.len() { 0.0 } else { 1.0 },
                traveled_distance: pt.cumulative_distance,
                elapsed_time: t_sec,
                progress: if track.total_time > 0.0 {
                    t_sec / track.total_time
                } else {
                    0.0
                },
                from_point: pt.clone(),
                to_point: pt.clone(),
            });
        }
    }

    let active_leg = track
        .legs
        .iter()
        .find(|leg| t_sec <= leg.end_time + 1e-9)
        .unwrap_or_else(|| track.legs.last().unwrap());
    let dur = active_leg.end_time - active_leg.start_time;
    let frac = if dur > 1e-9 {
        ((t_sec - active_leg.start_time) / dur).clamp(0.0, 1.0)
    } else {
        1.0
    };
    let coord = if active_leg.distance > 0.01 {
        geo_at_distance_and_azimuth(
            active_leg.start.coord,
            active_leg.distance * frac,
            active_leg.bearing,
        )
    } else {
        GeoPoint::new(
            active_leg.start.coord.lat
                + (active_leg.end.coord.lat - active_leg.start.coord.lat) * frac,
            active_leg.start.coord.lon
                + (active_leg.end.coord.lon - active_leg.start.coord.lon) * frac,
        )
    };

    Some(SimulationSample {
        coord,
        bearing: active_leg.bearing,
        phase: active_leg.phase.clone(),
        holding: false,
        leg_index: active_leg.index,
        leg: active_leg.clone(),
        leg_progress: frac,
        traveled_distance: active_leg.start_distance + active_leg.distance * frac,
        elapsed_time: t_sec,
        progress: if track.total_time > 0.0 {
            t_sec / track.total_time
        } else {
            0.0
        },
        from_point: active_leg.start.clone(),
        to_point: active_leg.end.clone(),
    })
}
