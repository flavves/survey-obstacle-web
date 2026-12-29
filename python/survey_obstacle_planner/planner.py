"""Ökmen Algorithm by Batuhan Ökmen: obstacle-aware UAV survey planning.

Combines Shapely CSG, a visibility graph with Dijkstra, and bounded 2-opt. See ALGORITHM.md in the
repository. Base grid generation is ported from QGroundControl's SurveyComplexItem.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, replace

from shapely.geometry import Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union
from shapely.prepared import prep
from shapely.validation import make_valid

from .geo import (
    LocalProjection,
    Point2D,
    geo_at_distance_and_azimuth,
    geo_azimuth,
    geo_distance,
)
from .i18n import get_planner_messages
from .models import (
    BatteryMissionPart,
    BatterySplitResult,
    CameraFootprint,
    CameraPreset,
    CircleObstacle,
    CoordType,
    EntryLocation,
    GeoPoint,
    MissionInput,
    Obstacle,
    OptimizationResult,
    PlannedWaypoint,
    PlanResult,
    PlanStats,
    PolygonObstacle,
    SimulationLeg,
    SimulationPoint,
    SimulationSample,
    SimulationTrack,
    SurveyOptions,
    coerce_geo_point,
)

GEOMETRY_TOLERANCE = 1e-5
DEFAULT_OBSTACLE_CLEARANCE = 2.0
ROUTING_TOLERANCE = 0.1
CIRCLE_SIDES = 8
MAX_TRANSECT_COUNT = 1000

Line2D = tuple[Point2D, Point2D]


def coord_type_label(coord_type: CoordType, lang: str = "en") -> str:
    pack = get_planner_messages(lang)
    return str(pack["coordLabels"].get(coord_type, pack["coordLabels"].get("default", "Waypoint")))


# =========================================================================
# 2D Vector & Segment Primitives
# =========================================================================


def _pt_dist(a: Point2D, b: Point2D) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _pt_sub(a: Point2D, b: Point2D) -> Point2D:
    return (a[0] - b[0], a[1] - b[1])


def _pt_add(a: Point2D, b: Point2D) -> Point2D:
    return (a[0] + b[0], a[1] + b[1])


def _pt_scale(a: Point2D, s: float) -> Point2D:
    return (a[0] * s, a[1] * s)


def _pt_dot(a: Point2D, b: Point2D) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _pt_cross(a: Point2D, b: Point2D) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _line_len(line: Line2D) -> float:
    return _pt_dist(line[0], line[1])


def _line_point_at(line: Line2D, t: float) -> Point2D:
    return (
        line[0][0] + (line[1][0] - line[0][0]) * t,
        line[0][1] + (line[1][1] - line[0][1]) * t,
    )


def _line_angle_deg(line: Line2D) -> float:
    dx = line[1][0] - line[0][0]
    dy = line[1][1] - line[0][1]
    deg = math.atan2(-dy, dx) * (180.0 / math.pi)
    if deg < 0.0:
        deg += 360.0
    return deg


def _distance_to_segment(point: Point2D, line: Line2D) -> float:
    d = _pt_sub(line[1], line[0])
    len_sq = _pt_dot(d, d)
    t = max(0.0, min(1.0, _pt_dot(_pt_sub(point, line[0]), d) / len_sq)) if len_sq > 0.0 else 0.0
    return _pt_dist(point, _line_point_at(line, t))


def _segment_intersection(l1: Line2D, l2: Line2D) -> Point2D | None:
    r = _pt_sub(l1[1], l1[0])
    s = _pt_sub(l2[1], l2[0])
    denom = _pt_cross(r, s)
    if abs(denom) < 1e-12:
        return None
    qp = _pt_sub(l2[0], l1[0])
    t = _pt_cross(qp, s) / denom
    u = _pt_cross(qp, r) / denom
    eps = 1e-9
    if -eps <= t <= 1.0 + eps and -eps <= u <= 1.0 + eps:
        tc = max(0.0, min(1.0, t))
        return _line_point_at(l1, tc)
    return None


def _rotate_point(point: Point2D, origin: Point2D, angle_deg: float) -> Point2D:
    radians = (math.pi / 180.0) * -angle_deg
    cos_r = math.cos(radians)
    sin_r = math.sin(radians)
    dx = point[0] - origin[0]
    dy = point[1] - origin[1]
    return (dx * cos_r - dy * sin_r + origin[0], dx * sin_r + dy * cos_r + origin[1])


def _clamp_grid_angle_90(grid_angle: float) -> float:
    angle = float(grid_angle)
    while angle > 90.0:
        angle -= 180.0
    while angle < -90.0:
        angle += 180.0
    return angle


def _signed_area(pts: Sequence[Point2D]) -> float:
    area2 = 0.0
    n = len(pts)
    for i in range(n):
        a = pts[i]
        b = pts[(i + 1) % n]
        area2 += a[0] * b[1] - b[0] * a[1]
    return area2 * 0.5


# =========================================================================
# Shapely 2D Area Wrapper (equivalent to Qt QPainterPath CSG)
# =========================================================================


def _extract_polygons(geom: BaseGeometry) -> list[Polygon]:
    if geom.is_empty:
        return []
    gtype = geom.geom_type
    if gtype == "Polygon":
        return [geom] if geom.area > 1e-10 else []  # type: ignore[list-item]
    if gtype in ("MultiPolygon", "GeometryCollection"):
        polys: list[Polygon] = []
        for part in geom.geoms:  # type: ignore[attr-defined]
            polys.extend(_extract_polygons(part))
        return polys
    return []


def _clean_polygonal(geom: BaseGeometry) -> BaseGeometry:
    if geom.is_empty:
        return Polygon()
    if not geom.is_valid:
        geom = make_valid(geom)
    polys = _extract_polygons(geom)
    if not polys:
        return Polygon()
    return unary_union(polys)


def _polygon_from_ring(ring: Sequence[Point2D]) -> BaseGeometry:
    if len(ring) < 3:
        return Polygon()
    return _clean_polygonal(Polygon(ring))


def _expand_area(geom: BaseGeometry, distance: float) -> BaseGeometry:
    if distance <= 0.0 or geom.is_empty:
        return geom
    buffered = geom.buffer(distance, join_style="mitre", mitre_limit=2.0)
    return _clean_polygonal(unary_union([geom, buffered]))


def _shrink_area(geom: BaseGeometry, distance: float) -> BaseGeometry:
    if distance <= 0.0 or geom.is_empty:
        return geom
    return _clean_polygonal(geom.buffer(-distance, join_style="mitre", mitre_limit=2.5))


def _area_rings(geom: BaseGeometry) -> list[list[Point2D]]:
    rings: list[list[Point2D]] = []
    for poly in _extract_polygons(geom):
        ext = [(float(x), float(y)) for x, y in list(poly.exterior.coords)[:-1]]
        if len(ext) >= 3:
            rings.append(ext)
        for interior in poly.interiors:
            hole = [(float(x), float(y)) for x, y in list(interior.coords)[:-1]]
            if len(hole) >= 3:
                rings.append(hole)
    return rings


def _area_outer_rings(geom: BaseGeometry) -> list[list[Point2D]]:
    rings: list[list[Point2D]] = []
    for poly in _extract_polygons(geom):
        ext = [(float(x), float(y)) for x, y in list(poly.exterior.coords)[:-1]]
        if len(ext) >= 3:
            rings.append(ext)
    return rings


# =========================================================================
# Boundary Inset & Per-Corner Shrink / Expand
# =========================================================================


def _offset_polygon_vertices(local_polygon: Sequence[Point2D], total_offsets: Sequence[float]) -> list[Point2D]:
    n = len(local_polygon)
    sign = 1.0 if _signed_area(local_polygon) >= 0.0 else -1.0
    result: list[Point2D] = []
    for i in range(n):
        prev_pt = local_polygon[(i - 1) % n]
        curr_pt = local_polygon[i]
        next_pt = local_polygon[(i + 1) % n]
        e_prev = _pt_sub(curr_pt, prev_pt)
        e_next = _pt_sub(next_pt, curr_pt)
        l_prev = math.hypot(e_prev[0], e_prev[1])
        l_next = math.hypot(e_next[0], e_next[1])
        d = float(total_offsets[i]) if i < len(total_offsets) else 0.0
        if abs(d) <= 1e-9 or l_prev < 1e-9 or l_next < 1e-9:
            result.append(curr_pt)
            continue
        n_prev = ((-e_prev[1] / l_prev) * sign, (e_prev[0] / l_prev) * sign)
        n_next = ((-e_next[1] / l_next) * sign, (e_next[0] / l_next) * sign)
        bx = n_prev[0] + n_next[0]
        by = n_prev[1] + n_next[1]
        denom = 1.0 + (n_prev[0] * n_next[0] + n_prev[1] * n_next[1])
        if denom < 1e-4:
            mx, my = n_prev
        else:
            mx = bx / denom
            my = by / denom
            m_len = math.hypot(mx, my)
            if m_len > 2.5:
                mx = (mx / m_len) * 2.5
                my = (my / m_len) * 2.5
        result.append((curr_pt[0] + mx * d, curr_pt[1] + my * d))
    return result


def _winding_number(pt: Point2D, ring: Sequence[Point2D]) -> int:
    """Standard 2D winding number of ``pt`` relative to directed polygon ``ring``."""
    wn = 0
    n = len(ring)
    px, py = pt
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        if y1 <= py:
            if y2 > py and ((x2 - x1) * (py - y1) - (px - x1) * (y2 - y1)) > 0.0:
                wn += 1
        elif y2 <= py and ((x2 - x1) * (py - y1) - (px - x1) * (y2 - y1)) < 0.0:
            wn -= 1
    return wn


def _compute_adjusted_survey_area(
    local_polygon: Sequence[Point2D],
    boundary_inset: float,
    vertex_offsets: Sequence[float],
) -> tuple[BaseGeometry, list[Point2D], bool]:
    n = len(local_polygon)
    inset = float(boundary_inset or 0.0)
    offsets = [float(vertex_offsets[i]) if i < len(vertex_offsets) else 0.0 for i in range(n)]
    has_per_vertex = any(abs(v) > 1e-6 for v in offsets)

    if abs(inset) <= 1e-6 and not has_per_vertex:
        return _polygon_from_ring(local_polygon), list(local_polygon), False

    if not has_per_vertex:
        base_area = _polygon_from_ring(local_polygon)
        area = _shrink_area(base_area, inset) if inset > 0.0 else _expand_area(base_area, -inset)
        adjusted_vertices = _offset_polygon_vertices(local_polygon, [inset] * n)
        return area, adjusted_vertices, True

    total_offsets = [inset + o for o in offsets]
    adjusted_vertices = _offset_polygon_vertices(local_polygon, total_offsets)
    signed_orig = _signed_area(local_polygon)
    signed_adj = _signed_area(adjusted_vertices)
    if signed_orig * signed_adj <= 0.0 or abs(signed_adj) < 1.0:
        return Polygon(), adjusted_vertices, True

    raw_poly = Polygon(adjusted_vertices)
    if raw_poly.is_valid:
        return _clean_polygonal(raw_poly), adjusted_vertices, True

    # Self-intersecting ring (e.g. an over-shrunk corner crossing an opposite edge):
    # keep only sub-polygons whose original winding matches the survey polygon orientation
    # (equivalent to Clipper's pftPositive fill rule, discarding inverted bowtie ears).
    orig_dir = 1 if signed_orig > 0.0 else -1
    positive_parts: list[Polygon] = []
    for part in _extract_polygons(make_valid(raw_poly)):
        rep = part.representative_point()
        if _winding_number((float(rep.x), float(rep.y)), adjusted_vertices) * orig_dir > 0:
            positive_parts.append(part)
    poly = unary_union(positive_parts) if positive_parts else Polygon()
    return _clean_polygonal(poly), adjusted_vertices, True


# =========================================================================
# Ökmen Algorithm core: SurveyPathPlanner (clipping, detours, reordering)
# Direct port of the author's SurveyComplexItem.cc:73-336 in mavlink/qgroundcontrol#15301
# =========================================================================


@dataclass
class _CoverageSegment:
    coverage: Line2D
    flight: Line2D


class SurveyPathPlanner:
    """Clip lines against a 2D area with holes and compute shortest collision-free paths."""

    def __init__(self, area: BaseGeometry) -> None:
        self._area = area
        self._prepared = prep(area) if not area.is_empty else None
        self._edges: list[Line2D] = []
        self._vertices: list[Point2D] = []
        self._graph: list[list[tuple[int, float]]] = []
        self._graph_built = False

        for ring in _area_rings(area):
            n = len(ring)
            for i in range(n):
                p1 = ring[i]
                p2 = ring[(i + 1) % n]
                if _pt_dist(p1, p2) > GEOMETRY_TOLERANCE:
                    self._edges.append((p1, p2))
                    if not self._has_vertex(p1):
                        self._vertices.append(p1)

    def _has_vertex(self, point: Point2D) -> bool:
        return any(_pt_dist(v, point) < GEOMETRY_TOLERANCE for v in self._vertices)

    def _contains(self, point: Point2D) -> bool:
        if self._prepared is not None and self._prepared.covers(Point(point[0], point[1])):
            return True
        return any(_distance_to_segment(point, edge) < GEOMETRY_TOLERANCE for edge in self._edges)

    def clip(self, line: Line2D) -> list[Line2D]:
        result: list[Line2D] = []
        direction = _pt_sub(line[1], line[0])
        length_sq = _pt_dot(direction, direction)
        if length_sq < GEOMETRY_TOLERANCE * GEOMETRY_TOLERANCE:
            return result

        params: list[float] = [0.0, 1.0]

        def add_param(pt: Point2D) -> None:
            t = _pt_dot(_pt_sub(pt, line[0]), direction) / length_sq
            if 0.0 < t < 1.0:
                params.append(t)

        for edge in self._edges:
            hit = _segment_intersection(line, edge)
            if hit is not None:
                add_param(hit)
            else:
                if _distance_to_segment(edge[0], line) < GEOMETRY_TOLERANCE:
                    add_param(edge[0])
                if _distance_to_segment(edge[1], line) < GEOMETRY_TOLERANCE:
                    add_param(edge[1])

        params.sort()
        param_tol = GEOMETRY_TOLERANCE / math.sqrt(length_sq)
        unique_params = [params[0]]
        for t in params[1:]:
            if abs(t - unique_params[-1]) >= param_tol:
                unique_params.append(t)

        for i in range(1, len(unique_params)):
            mid = _line_point_at(line, (unique_params[i - 1] + unique_params[i]) * 0.5)
            if self._contains(mid):
                part: Line2D = (
                    _line_point_at(line, unique_params[i - 1]),
                    _line_point_at(line, unique_params[i]),
                )
                if result and _pt_dist(result[-1][1], part[0]) < GEOMETRY_TOLERANCE:
                    result[-1] = (result[-1][0], part[1])
                else:
                    result.append(part)
        return result

    def _clear(self, line: Line2D) -> bool:
        if _line_len(line) < GEOMETRY_TOLERANCE:
            return self._contains(line[0])
        parts = self.clip(line)
        return (
            len(parts) == 1
            and _pt_dist(parts[0][0], line[0]) < GEOMETRY_TOLERANCE
            and _pt_dist(parts[0][1], line[1]) < GEOMETRY_TOLERANCE
        )

    def _build_graph(self) -> None:
        n = len(self._vertices)
        self._graph = [[] for _ in range(n)]
        for i in range(n):
            vi = self._vertices[i]
            for j in range(i + 1, n):
                vj = self._vertices[j]
                if self._clear((vi, vj)):
                    dist = _pt_dist(vi, vj)
                    self._graph[i].append((j, dist))
                    self._graph[j].append((i, dist))
        self._graph_built = True

    def shortest_path(self, start: Point2D, end: Point2D) -> list[Point2D]:
        if self._clear((start, end)):
            return [start, end]
        if not self._graph_built:
            self._build_graph()

        n = len(self._vertices)
        inf = float("inf")
        distances = [inf] * n
        to_end = [inf] * n
        previous = [-1] * n
        visited = [False] * n

        for i, v in enumerate(self._vertices):
            if self._clear((start, v)):
                distances[i] = _pt_dist(start, v)
            if self._clear((v, end)):
                to_end[i] = _pt_dist(v, end)

        best_distance = inf
        goal = -1
        for _ in range(n):
            current = -1
            for i in range(n):
                if not visited[i] and (current < 0 or distances[i] < distances[current]):
                    current = i
            if current < 0 or not math.isfinite(distances[current]) or distances[current] >= best_distance:
                break
            visited[current] = True
            if distances[current] + to_end[current] < best_distance:
                best_distance = distances[current] + to_end[current]
                goal = current
            for nxt, cost in self._graph[current]:
                cand = distances[current] + cost
                if cand < distances[nxt]:
                    distances[nxt] = cand
                    previous[nxt] = current

        if goal < 0:
            return []
        result = [end]
        idx = goal
        while idx >= 0:
            result.append(self._vertices[idx])
            idx = previous[idx]
        result.append(start)
        result.reverse()
        return result

    def optimize_order(
        self,
        segments: list[_CoverageSegment],
        *,
        free_ends: bool = False,
        approach_from: Point2D | None = None,
        return_to: Point2D | None = None,
    ) -> list[_CoverageSegment]:
        """Reorder and reverse segments to shorten the detours between them.

        With ``free_ends`` the route may start and end at any segment. ``approach_from`` and ``return_to`` then
        add the straight distance to the first and from the last segment, such as the legs to Home.
        """
        if len(segments) < (2 if free_ends else 4):
            return segments

        sweep_order: list[int] = []
        sweeps: list[int] = []
        sweep = 0
        for i, seg in enumerate(segments):
            sweep_order.append(i * 2)
            if i > 0:
                prev_vec = _pt_sub(segments[i - 1].coverage[1], segments[i - 1].coverage[0])
                curr_vec = _pt_sub(seg.coverage[1], seg.coverage[0])
                if abs(_pt_dot(prev_vec, curr_vec)) < 0.5 * _line_len(segments[i - 1].coverage) * _line_len(seg.coverage):
                    sweep += 1
            sweeps.append(sweep)

        def endpoint(index: int) -> Point2D:
            seg = segments[index >> 1]
            return seg.flight[1] if (index & 1) else seg.flight[0]

        dist_cache: dict[tuple[int, int], float] = {}

        def distance(src: int, dst: int) -> float:
            key = (src, dst) if src <= dst else (dst, src)
            cached = dist_cache.get(key)
            if cached is not None:
                return cached
            path = self.shortest_path(endpoint(src), endpoint(dst))
            if not path:
                length = float("inf")
            else:
                length = sum(_pt_dist(path[k - 1], path[k]) for k in range(1, len(path)))
            dist_cache[key] = length
            return length

        def straight(src: int, dst: int) -> float:
            return _pt_dist(endpoint(src), endpoint(dst))

        outside = -1  # the open side of the first and last segment

        def leg(measure: Callable[[int, int], float], src: int, dst: int) -> float:
            if src == outside:
                return _pt_dist(approach_from, endpoint(dst)) if approach_from is not None else 0.0
            if dst == outside:
                return _pt_dist(endpoint(src), return_to) if return_to is not None else 0.0
            return measure(src, dst)

        def exit_before(order: list[int], i: int) -> int:
            return order[i - 1] ^ 1 if i > 0 else outside

        def entry_at(order: list[int], i: int) -> int:
            return order[i] if i < len(order) else outside

        max_passes = 4
        search_window = 64
        max_moved = 3

        def reverse_pass(order: list[int], is_open: bool) -> bool:
            """Reverse runs of segments, and their directions, where that shortens the route."""
            lowest = 0 if is_open else 1
            highest = len(order) - (1 if is_open else 2)
            improved = False
            for first in range(lowest, highest + 1):
                before = exit_before(order, first)
                start = order[first]
                for last in range(first, min(first + search_window, highest) + 1):
                    if sweeps[order[last] >> 1] != sweeps[start >> 1]:
                        break
                    end = order[last] ^ 1
                    after = entry_at(order, last + 1)
                    original = leg(distance, before, start) + leg(distance, end, after)
                    if (
                        leg(straight, before, end) + leg(straight, start, after) + ROUTING_TOLERANCE >= original
                        or leg(distance, before, end) + leg(distance, start, after) + ROUTING_TOLERANCE >= original
                    ):
                        continue
                    order[first : last + 1] = [idx ^ 1 for idx in reversed(order[first : last + 1])]
                    improved = True
                    break
            return improved

        def try_move(order: list[int], first: int, length: int) -> bool:
            """Move a short run of segments to another gap of the same sweep, either way round."""
            past = first + length
            sweep_index = sweeps[order[first] >> 1]
            if past > len(order) or sweeps[order[past - 1] >> 1] != sweep_index:
                return False
            before = exit_before(order, first)
            start = order[first]
            end = order[past - 1] ^ 1
            after = entry_at(order, past)
            if before == outside and after == outside:
                return False
            around = leg(distance, before, start) + leg(distance, end, after)
            closed = leg(distance, before, after)
            if closed + ROUTING_TOLERANCE >= around:
                return False
            for gap in range(max(0, first - search_window), min(len(order), past + search_window) + 1):
                if first <= gap <= past:
                    continue
                left = exit_before(order, gap)
                right = entry_at(order, gap)
                if (left == outside or sweeps[left >> 1] != sweep_index) and (
                    right == outside or sweeps[right >> 1] != sweep_index
                ):
                    continue
                original = around + leg(distance, left, right)
                for head, tail in ((start, end), (end, start)):
                    if (
                        closed + leg(straight, left, head) + leg(straight, tail, right) + ROUTING_TOLERANCE >= original
                        or closed + leg(distance, left, head) + leg(distance, tail, right) + ROUTING_TOLERANCE
                        >= original
                    ):
                        continue
                    moved = order[first:past]
                    if head == end:
                        moved = [idx ^ 1 for idx in reversed(moved)]
                    del order[first:past]
                    target = gap - length if gap > first else gap
                    order[target:target] = moved
                    return True
            return False

        def move_pass(order: list[int]) -> bool:
            improved = False
            for first in range(len(order)):
                if any(try_move(order, first, length) for length in range(1, max_moved + 1)):
                    improved = True
            return improved

        def search(order: list[int]) -> list[int]:
            for _ in range(max_passes):
                if not reverse_pass(order, False):
                    break
            if free_ends:
                for _ in range(max_passes):
                    was_reversed = reverse_pass(order, True)
                    was_moved = move_pass(order)
                    if not was_reversed and not was_moved:
                        break
            return order

        def route_length(order: list[int]) -> float:
            inner = sum(leg(distance, exit_before(order, i), order[i]) for i in range(len(order)))
            return inner + leg(distance, order[-1] ^ 1, outside)

        order = search(list(sweep_order))
        if free_ends:
            # Both flight directions of the sweep are tried, because neither end is given.
            other = search([idx ^ 1 for idx in sweep_order])
            if route_length(other) + ROUTING_TOLERANCE < route_length(order):
                order = other

        optimized: list[_CoverageSegment] = []
        for idx in order:
            orig = segments[idx >> 1]
            if idx & 1:
                optimized.append(
                    _CoverageSegment(
                        coverage=(orig.coverage[1], orig.coverage[0]),
                        flight=(orig.flight[1], orig.flight[0]),
                    )
                )
            else:
                optimized.append(_CoverageSegment(coverage=orig.coverage, flight=orig.flight))
        return optimized


# =========================================================================
# Transect Generation & Obstacle Avoidance Pipeline
# =========================================================================


def _intersect_lines_with_polygon(line_list: Sequence[Line2D], closed_poly: Sequence[Point2D]) -> list[Line2D]:
    result_lines: list[Line2D] = []
    edge_count = len(closed_poly) - 1
    for line in line_list:
        intersections: list[Point2D] = []
        for j in range(edge_count):
            hit = _segment_intersection(line, (closed_poly[j], closed_poly[j + 1]))
            if hit is not None and not any(_pt_dist(p, hit) < 1e-7 for p in intersections):
                intersections.append(hit)
        if len(intersections) > 1:
            first_pt = intersections[0]
            second_pt = intersections[1]
            max_dist = 0.0
            for a in range(len(intersections)):
                for b in range(a + 1, len(intersections)):
                    d = _pt_dist(intersections[a], intersections[b])
                    if d > max_dist:
                        first_pt = intersections[a]
                        second_pt = intersections[b]
                        max_dist = d
            result_lines.append((first_pt, second_pt))
    return result_lines


def _adjust_line_direction(line_list: Sequence[Line2D]) -> list[Line2D]:
    result: list[Line2D] = []
    first_angle = 0.0
    for i, line in enumerate(line_list):
        ang = _line_angle_deg(line)
        if i == 0:
            first_angle = ang
        diff = abs(ang - first_angle)
        if diff > 180.0:
            diff = 360.0 - diff
        if diff > 1.0:
            result.append((line[1], line[0]))
        else:
            result.append(line)
    return result


def _adjust_transects_to_entry(transects: list[list[GeoPoint]], entry_point: EntryLocation) -> None:
    if not transects:
        return
    reverse_points = entry_point in (EntryLocation.BOTTOM_LEFT, EntryLocation.BOTTOM_RIGHT)
    reverse_transects = entry_point in (EntryLocation.TOP_RIGHT, EntryLocation.BOTTOM_RIGHT)
    if reverse_points:
        for t in transects:
            t.reverse()
    if reverse_transects:
        transects.reverse()


def _optimize_transects_for_shortest_distance(distance_coord: GeoPoint, transects: list[list[GeoPoint]]) -> None:
    if not transects:
        return
    dists = [
        geo_distance(transects[0][0], distance_coord),
        geo_distance(transects[0][-1], distance_coord),
        geo_distance(transects[-1][0], distance_coord),
        geo_distance(transects[-1][-1], distance_coord),
    ]
    shortest_idx = min(range(4), key=lambda k: dists[k])
    if shortest_idx > 1:
        transects.reverse()
    if shortest_idx & 1:
        for t in transects:
            t.reverse()


def _route_crosses(
    transects: Sequence[Sequence[tuple[GeoPoint, CoordType]]],
    area: BaseGeometry,
    proj: LocalProjection,
) -> bool:
    """On a concave field the base route also crosses the notches, which lie outside the flight area."""
    checker = SurveyPathPlanner(area)
    points = [proj.to_local(coord) for transect in transects for coord, _ in transect]
    return any(checker.clip(leg) for leg in zip(points, points[1:]))


def _build_exclusion_areas(
    obstacles: Sequence[Obstacle],
    proj: LocalProjection,
    grid_angle_deg: float,
    clearance: float,
) -> BaseGeometry:
    geoms: list[BaseGeometry] = []
    expand_dist = max(0.0, float(clearance)) + ROUTING_TOLERANCE

    for obs in obstacles:
        if obs.inclusion:
            continue
        if isinstance(obs, PolygonObstacle):
            if len(obs.vertices) < 3:
                continue
            local_poly = [proj.to_local(c) for c in obs.vertices]
            poly_area = _polygon_from_ring(local_poly)
            if not poly_area.is_empty:
                geoms.append(_expand_area(poly_area, expand_dist))
        elif isinstance(obs, CircleObstacle):
            if not (math.isfinite(obs.center.lat) and math.isfinite(obs.center.lon)):
                continue
            radius = float(obs.radius)
            if not math.isfinite(radius) or radius <= 0.0:
                continue
            expanded_radius = (radius + expand_dist) / math.cos(math.pi / CIRCLE_SIDES)
            rotation = math.pi / CIRCLE_SIDES - (grid_angle_deg * math.pi) / 180.0
            cx, cy = proj.to_local(obs.center)
            octagon = [
                (
                    cx + math.cos(rotation + 2.0 * math.pi * v / CIRCLE_SIDES) * expanded_radius,
                    cy + math.sin(rotation + 2.0 * math.pi * v / CIRCLE_SIDES) * expanded_radius,
                )
                for v in range(CIRCLE_SIDES)
            ]
            oct_area = _polygon_from_ring(octagon)
            if not oct_area.is_empty:
                geoms.append(oct_area)

    return _clean_polygonal(unary_union(geoms)) if geoms else Polygon()


def _build_single_polygon_transects(
    polygon_points: Sequence[Point2D],
    options: SurveyOptions,
    proj: LocalProjection,
    refly: bool,
    existing_transects: Sequence[list[tuple[GeoPoint, CoordType]]],
    start_target_coord: GeoPoint | None = None,
) -> list[list[tuple[GeoPoint, CoordType]]]:
    if len(polygon_points) < 3:
        return []
    closed_poly = [*polygon_points, polygon_points[0]]
    xs = [p[0] for p in polygon_points]
    ys = [p[1] for p in polygon_points]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    bounding_center = ((min_x + max_x) * 0.5, (min_y + max_y) * 0.5)
    diagonal = math.hypot(max_x - min_x, max_y - min_y)
    max_width = diagonal * 1.5
    if max_width <= 0.0:
        return []

    grid_angle = _clamp_grid_angle_90(options.grid_angle) + (90.0 if refly else 0.0)
    grid_spacing = float(options.spacing)
    line_list: list[Line2D] = []

    if not math.isfinite(grid_spacing) or grid_spacing <= 0.0:
        half_w = max_width * 0.5
        line_list.append(
            (
                _rotate_point((bounding_center[0], bounding_center[1] - half_w), bounding_center, grid_angle),
                _rotate_point((bounding_center[0], bounding_center[1] + half_w), bounding_center, grid_angle),
            )
        )
    else:
        grid_spacing = max(grid_spacing, diagonal / MAX_TRANSECT_COUNT)
        half_w = max_width * 0.5
        transect_x = bounding_center[0] - half_w
        transect_x_max = transect_x + max_width
        while transect_x < transect_x_max:
            line_list.append(
                (
                    _rotate_point((transect_x, bounding_center[1] - half_w), bounding_center, grid_angle),
                    _rotate_point((transect_x, bounding_center[1] + half_w), bounding_center, grid_angle),
                )
            )
            transect_x += grid_spacing

    intersect_lines = _intersect_lines_with_polygon(line_list, closed_poly)
    if len(intersect_lines) < 2 and line_list:
        first_line = line_list[0]
        line_center = _line_point_at(first_line, 0.5)
        offset = _pt_sub(bounding_center, line_center)
        center_line = (_pt_add(first_line[0], offset), _pt_add(first_line[1], offset))
        intersect_lines = _intersect_lines_with_polygon([center_line], closed_poly)

    result_lines = _adjust_line_direction(intersect_lines)
    transects: list[list[GeoPoint]] = [[proj.to_geo(line[0]), proj.to_geo(line[1])] for line in result_lines]

    if not refly and start_target_coord is not None:
        _optimize_transects_for_shortest_distance(start_target_coord, transects)
    else:
        _adjust_transects_to_entry(transects, EntryLocation(int(options.entry_point)))

    if refly and existing_transects:
        _optimize_transects_for_shortest_distance(existing_transects[-1][-1][0], transects)

    if options.fly_alternate_transects:
        alt = [t for i, t in enumerate(transects) if (i & 1) == 0]
        alt.extend(transects[i] for i in range(len(transects) - 1, 0, -1) if (i & 1) == 1)
        transects = alt

    # Lawnmower pattern
    reverse_vertices = False
    for i in range(len(transects)):
        if reverse_vertices:
            transects[i] = list(reversed(transects[i]))
        reverse_vertices = not reverse_vertices

    turnaround = max(0.0, float(options.turnaround_distance or 0.0))
    trigger_dist = max(0.0, float(options.trigger_distance or 0.0))
    built: list[list[tuple[GeoPoint, CoordType]]] = []

    for entry, exit_pt in transects:
        item: list[tuple[GeoPoint, CoordType]] = []
        if turnaround > 0.0:
            az = geo_azimuth(entry, exit_pt)
            item.append((geo_at_distance_and_azimuth(entry, -turnaround, az), CoordType.TURNAROUND))
        item.append((entry, CoordType.SURVEY_ENTRY))
        if options.hover_and_capture and trigger_dist > 0.0:
            seg_len = geo_distance(entry, exit_pt)
            az = geo_azimuth(entry, exit_pt)
            d = trigger_dist
            while d < seg_len:
                item.append((geo_at_distance_and_azimuth(entry, d, az), CoordType.INTERIOR_HOVER_TRIGGER))
                d += trigger_dist
        item.append((exit_pt, CoordType.SURVEY_EXIT))
        if turnaround > 0.0:
            az = geo_azimuth(exit_pt, entry)
            item.append((geo_at_distance_and_azimuth(exit_pt, -turnaround, az), CoordType.TURNAROUND))
        built.append(item)

    return built


def _plan_survey_single(
    raw_poly: list[GeoPoint],
    obs_list: list[Obstacle],
    opts: SurveyOptions,
) -> PlanResult:
    """Execute single-angle obstacle-avoiding survey planning."""
    msg = get_planner_messages(opts.lang)

    if len(raw_poly) < 3:
        return PlanResult(ok=False, error=msg["minVertices"], error_code="minVertices")

    origin = raw_poly[0]
    proj = LocalProjection(origin)
    local_raw_poly = [proj.to_local(c) for c in raw_poly]
    raw_survey_area_sqm = _polygon_from_ring(local_raw_poly).area

    survey_area, adjusted_vertices, is_adjusted = _compute_adjusted_survey_area(
        local_raw_poly, opts.boundary_inset, opts.vertex_offsets
    )
    effective_survey_rings = [[proj.to_geo(pt) for pt in ring] for ring in _area_outer_rings(survey_area)]
    adjusted_vertices_geo = [proj.to_geo(pt) for pt in adjusted_vertices]

    valid_start_idx: int | None = (
        opts.start_vertex_index
        if opts.start_vertex_index is not None and 0 <= opts.start_vertex_index < len(raw_poly)
        else None
    )

    if survey_area.is_empty or not effective_survey_rings:
        return PlanResult(
            ok=False,
            error=msg["insetCollapsed"],
            error_code="insetCollapsed",
            adjusted_vertices=adjusted_vertices_geo,
            boundary_adjusted=is_adjusted,
            start_vertex_index=valid_start_idx,
        )

    effective_local_poly: Sequence[Point2D] = local_raw_poly
    if is_adjusted:
        outer_rings = _area_outer_rings(survey_area)
        effective_local_poly = max(outer_rings, key=lambda r: abs(_signed_area(r)))

    start_target_coord: GeoPoint | None = None
    if valid_start_idx is not None:
        start_target_coord = adjusted_vertices_geo[valid_start_idx] if is_adjusted else raw_poly[valid_start_idx]

    # Phase 1: Base grid transects (primary + optional 90-degree refly)
    transects = _build_single_polygon_transects(
        effective_local_poly, opts, proj, False, [], start_target_coord
    )
    if opts.refly_90_degrees and transects:
        transects.extend(_build_single_polygon_transects(effective_local_poly, opts, proj, True, transects, None))

    active_exclusions = [o for o in obs_list if not o.inclusion]
    turnaround = max(0.0, float(opts.turnaround_distance or 0.0))
    flight_area = _expand_area(survey_area, turnaround)
    obstacle_area = (
        _build_exclusion_areas(active_exclusions, proj, opts.grid_angle, opts.clearance)
        if active_exclusions
        else Polygon()
    )
    expanded_obstacle_rings = [[proj.to_geo(pt) for pt in ring] for ring in _area_rings(obstacle_area)]

    obstacle_avoidance_active = False
    obstacle_error = ""
    obstacle_error_code = ""
    transition_distance = 0.0
    unoptimized_distance: float | None = None

    # Phase 2: Clip transects & connect segments via Visibility Graph + Dijkstra + bounded 2-opt
    if (
        transects
        and not obstacle_area.is_empty
        and (obstacle_area.intersects(flight_area) or _route_crosses(transects, obstacle_area, proj))
    ):
        obstacle_avoidance_active = True
        coverage_area = _clean_polygonal(survey_area.difference(obstacle_area))
        routing_area = _clean_polygonal(flight_area.difference(obstacle_area))
        coverage_planner = SurveyPathPlanner(coverage_area)
        routing_planner = SurveyPathPlanner(routing_area)

        segments: list[_CoverageSegment] = []
        for transect in transects:
            entry = next((p[0] for p in transect if p[1] == CoordType.SURVEY_ENTRY), None)
            exit_pt = next((p[0] for p in transect if p[1] == CoordType.SURVEY_EXIT), None)
            if entry is None or exit_pt is None:
                continue
            for coverage in coverage_planner.clip((proj.to_local(entry), proj.to_local(exit_pt))):
                flight = coverage
                if turnaround > 0.0:
                    cov_len = _line_len(coverage)
                    if cov_len > GEOMETRY_TOLERANCE:
                        ext = _pt_scale(_pt_sub(coverage[1], coverage[0]), turnaround / cov_len)
                        before = routing_planner.clip((_pt_sub(coverage[0], ext), coverage[0]))
                        if before and _pt_dist(before[-1][1], coverage[0]) < GEOMETRY_TOLERANCE:
                            flight = (before[-1][0], flight[1])
                        after = routing_planner.clip((coverage[1], _pt_add(coverage[1], ext)))
                        if after and _pt_dist(after[0][0], coverage[1]) < GEOMETRY_TOLERANCE:
                            flight = (flight[0], after[0][1])
                segments.append(_CoverageSegment(coverage=coverage, flight=flight))
                if len(segments) > MAX_TRANSECT_COUNT:
                    obstacle_error_code = "tooManySegments"
                    obstacle_error = msg["tooManySegments"]
                    transects = []
                    break
            if obstacle_error:
                break

        if not obstacle_error:
            # A pinned start corner keeps the start, so it switches free endpoints off.
            free_ends = opts.free_endpoints and valid_start_idx is None
            if not opts.fly_alternate_transects and opts.optimize_order and len(segments) >= (2 if free_ends else 4):
                raw_dist = 0.0
                prev_end: Point2D | None = None
                raw_valid = True
                for seg in segments:
                    if prev_end is not None:
                        p = routing_planner.shortest_path(prev_end, seg.flight[0])
                        if not p:
                            raw_valid = False
                            break
                        raw_dist += sum(_pt_dist(p[k - 1], p[k]) for k in range(1, len(p)))
                    raw_dist += _line_len(seg.flight)
                    prev_end = seg.flight[1]
                if raw_valid:
                    unoptimized_distance = raw_dist
                home = proj.to_local(coerce_geo_point(opts.home_position)) if opts.home_position is not None else None
                segments = routing_planner.optimize_order(
                    segments,
                    free_ends=free_ends,
                    approach_from=home if opts.route_approach else None,
                    return_to=home if opts.route_return else None,
                )

            planned: list[list[tuple[GeoPoint, CoordType]]] = []
            current: Point2D | None = None
            trigger_dist = max(0.0, float(opts.trigger_distance or 0.0))

            for seg in segments:
                if planned and current is not None:
                    path = routing_planner.shortest_path(current, seg.flight[0])
                    if not path:
                        obstacle_error_code = "noSafePath"
                        obstacle_error = msg["noSafePath"]
                        transects = []
                        break
                    for i in range(1, len(path) - 1):
                        planned[-1].append((proj.to_geo(path[i]), CoordType.INTERIOR))

                t_item: list[tuple[GeoPoint, CoordType]] = []
                if turnaround > 0.0:
                    t_item.append((proj.to_geo(seg.flight[0]), CoordType.TURNAROUND))
                entry_geo = proj.to_geo(seg.coverage[0])
                exit_geo = proj.to_geo(seg.coverage[1])
                t_item.append((entry_geo, CoordType.SURVEY_ENTRY))
                if opts.hover_and_capture and trigger_dist > 0.0:
                    seg_len = geo_distance(entry_geo, exit_geo)
                    az = geo_azimuth(entry_geo, exit_geo)
                    d = trigger_dist
                    while d < seg_len:
                        t_item.append((geo_at_distance_and_azimuth(entry_geo, d, az), CoordType.INTERIOR_HOVER_TRIGGER))
                        d += trigger_dist
                t_item.append((exit_geo, CoordType.SURVEY_EXIT))
                if turnaround > 0.0:
                    t_item.append((proj.to_geo(seg.flight[1]), CoordType.TURNAROUND))
                planned.append(t_item)
                current = seg.flight[1]

            if not obstacle_error:
                if not planned:
                    obstacle_error_code = "noAreaLeft"
                    obstacle_error = msg["noAreaLeft"]
                transects = planned

    # Phase 3: Approach & Departure (RTL) obstacle transitions
    approach_points: list[GeoPoint] = []
    departure_points: list[GeoPoint] = []
    if not obstacle_error and transects and opts.home_position is not None and (opts.route_approach or opts.route_return):
        survey_entry = transects[0][0][0]
        survey_exit = transects[-1][-1][0]
        home = coerce_geo_point(opts.home_position)

        if not obstacle_area.is_empty:
            min_x, min_y, max_x, max_y = obstacle_area.bounds
            for coord in (home, survey_entry, survey_exit):
                lx, ly = proj.to_local(coord)
                min_x = min(min_x, lx)
                max_x = max(max_x, lx)
                min_y = min(min_y, ly)
                max_y = max(max_y, ly)
            margin = max(0.0, float(opts.clearance)) + ROUTING_TOLERANCE
            trans_area = _clean_polygonal(box(min_x - margin, min_y - margin, max_x + margin, max_y + margin).difference(obstacle_area))
            trans_planner = SurveyPathPlanner(trans_area)

            approach = (
                trans_planner.shortest_path(proj.to_local(home), proj.to_local(survey_entry))
                if opts.route_approach
                else []
            )
            departure = (
                trans_planner.shortest_path(proj.to_local(survey_exit), proj.to_local(home))
                if opts.route_return
                else []
            )
            if (opts.route_approach and not approach) or (opts.route_return and not departure):
                obstacle_error_code = "noTransitionPath"
                obstacle_error = msg["noTransitionPath"]
                transects = []
            else:
                if len(approach) > 2:
                    obstacle_avoidance_active = True
                    for i in range(len(approach) - 2, 0, -1):
                        coord = proj.to_geo(approach[i])
                        transition_distance += geo_distance(coord, transects[0][0][0])
                        transects[0].insert(0, (coord, CoordType.INTERIOR))
                if len(approach) >= 2:
                    approach_points = [proj.to_geo(p) for p in approach]
                if len(departure) > 2:
                    obstacle_avoidance_active = True
                    for i in range(1, len(departure)):
                        coord = proj.to_geo(departure[i])
                        transition_distance += geo_distance(coord, transects[-1][-1][0])
                        transects[-1].append((coord, CoordType.INTERIOR))
                if len(departure) >= 2:
                    departure_points = [proj.to_geo(p) for p in departure]
        else:
            if opts.route_approach:
                approach_points = [home, survey_entry]
            if opts.route_return:
                departure_points = [survey_exit, home]

    if obstacle_error:
        return PlanResult(
            ok=False,
            error=obstacle_error,
            error_code=obstacle_error_code,
            obstacle_avoidance_active=obstacle_avoidance_active,
            expanded_obstacle_rings=expanded_obstacle_rings,
            effective_survey_rings=effective_survey_rings,
            adjusted_vertices=adjusted_vertices_geo,
            boundary_adjusted=is_adjusted,
            start_vertex_index=valid_start_idx,
        )

    # Flatten into ordered waypoints & coverage/transit segments
    waypoints: list[PlannedWaypoint] = []
    coverage_segments: list[tuple[GeoPoint, GeoPoint]] = []
    transit_segments: list[tuple[GeoPoint, GeoPoint]] = []
    total_distance = 0.0
    coverage_distance = 0.0
    transit_distance = 0.0
    capture_stops = 0
    seq = 1

    for t_idx, transect in enumerate(transects):
        in_coverage = False
        for coord, coord_type in transect:
            if waypoints:
                prev = waypoints[-1]
                seg_dist = geo_distance(prev.coord, coord)
                if seg_dist < 1e-4 and prev.coord_type == coord_type:
                    continue
                total_distance += seg_dist
                if in_coverage and coord_type in (CoordType.SURVEY_EXIT, CoordType.INTERIOR_HOVER_TRIGGER):
                    coverage_distance += seg_dist
                    coverage_segments.append((prev.coord, coord))
                else:
                    transit_distance += seg_dist
                    transit_segments.append((prev.coord, coord))

            if coord_type == CoordType.SURVEY_ENTRY:
                in_coverage = True
                capture_stops += 1
            elif coord_type == CoordType.INTERIOR_HOVER_TRIGGER:
                capture_stops += 1
            elif coord_type == CoordType.SURVEY_EXIT:
                in_coverage = False
                capture_stops += 1

            waypoints.append(
                PlannedWaypoint(
                    seq=seq,
                    coord=coord,
                    coord_type=coord_type,
                    transect_index=t_idx,
                    altitude=float(opts.altitude),
                )
            )
            seq += 1

    trigger_dist = max(0.0, float(opts.trigger_distance or 0.0))
    camera_shots = 0
    if trigger_dist > 0.0:
        if opts.hover_and_capture:
            camera_shots = capture_stops
        else:
            for t in transects:
                entry = next((p[0] for p in t if p[1] == CoordType.SURVEY_ENTRY), None)
                exit_pt = next((p[0] for p in t if p[1] == CoordType.SURVEY_EXIT), None)
                if entry is not None and exit_pt is not None:
                    camera_shots += math.ceil(geo_distance(entry, exit_pt) / trigger_dist)

    # Include outer Home -> first WP and last WP -> Home legs so total_distance, transit_distance,
    # and estimated_time_seconds match the full flight path & build_simulation_track() identically.
    home_approach_extra = 0.0
    home_return_extra = 0.0
    if opts.home_position is not None and waypoints:
        home_pt = coerce_geo_point(opts.home_position)
        if opts.route_approach:
            d_start = geo_distance(home_pt, waypoints[0].coord)
            if d_start > 0.05:
                home_approach_extra = d_start
        if opts.route_return:
            d_end = geo_distance(waypoints[-1].coord, home_pt)
            if d_end > 0.05:
                home_return_extra = d_end

    home_transition_extra = home_approach_extra + home_return_extra
    total_distance += home_transition_extra
    transit_distance += home_transition_extra
    transition_distance += home_transition_extra

    hover_delay_seconds = float(capture_stops) if opts.hover_and_capture else 0.0
    speed = max(0.5, float(opts.speed or 5.0))
    estimated_time_seconds = total_distance / speed + hover_delay_seconds
    survey_area_sqm = survey_area.area
    effective_area_sqm = (
        survey_area_sqm
        if obstacle_area.is_empty
        else _clean_polygonal(survey_area.difference(obstacle_area)).area
    )

    saved_by_2opt = (
        unoptimized_distance - (total_distance - transition_distance)
        if unoptimized_distance is not None and unoptimized_distance > total_distance - transition_distance + 0.1
        else 0.0
    )
    saved_pct = (saved_by_2opt / unoptimized_distance) * 100.0 if unoptimized_distance and saved_by_2opt > 0 else 0.0

    return PlanResult(
        ok=True,
        obstacle_avoidance_active=obstacle_avoidance_active,
        transects=transects,
        waypoints=waypoints,
        coverage_segments=coverage_segments,
        transit_segments=transit_segments,
        approach_points=approach_points,
        departure_points=departure_points,
        expanded_obstacle_rings=expanded_obstacle_rings,
        effective_survey_rings=effective_survey_rings,
        adjusted_vertices=adjusted_vertices_geo,
        boundary_adjusted=is_adjusted,
        start_vertex_index=valid_start_idx,
        stats=PlanStats(
            transect_count=len(transects),
            waypoint_count=len(waypoints),
            total_distance=total_distance,
            coverage_distance=coverage_distance,
            transit_distance=transit_distance,
            transition_distance=transition_distance,
            raw_survey_area_sqm=raw_survey_area_sqm,
            survey_area_sqm=survey_area_sqm,
            effective_area_sqm=effective_area_sqm,
            camera_shots=camera_shots,
            hover_delay_seconds=hover_delay_seconds,
            estimated_time_seconds=estimated_time_seconds,
            unoptimized_distance=unoptimized_distance,
            saved_by_2opt=saved_by_2opt,
            saved_by_2opt_percent=saved_pct,
        ),
    )


def _normalize_optimal_angle(angle: float) -> int:
    a = round(float(angle))
    while a > 90:
        a -= 180
    while a <= -90:
        a += 180
    return 0 if a == 0 else a


def _circular_angle_diff_deg(a: float, b: float) -> float:
    d = abs(_normalize_optimal_angle(a) - _normalize_optimal_angle(b))
    return 180.0 - d if d > 90.0 else float(d)


def _collect_geometry_edge_angles(
    survey_polygon: Sequence[GeoPoint],
    obstacles: Sequence[Obstacle],
) -> list[int]:
    angles: list[int] = []
    if len(survey_polygon) < 3:
        return angles
    proj = LocalProjection(survey_polygon[0])

    def add_ring(ring: Sequence[GeoPoint]) -> None:
        if len(ring) < 2:
            return
        local = [proj.to_local(c) for c in ring]
        n = len(local)
        for i in range(n):
            p1 = local[i]
            p2 = local[(i + 1) % n]
            dx = p2[0] - p1[0]
            dy = p2[1] - p1[1]
            if math.hypot(dx, dy) > 1e-3:
                parallel = _normalize_optimal_angle(math.degrees(math.atan2(dx, dy)))
                perp = _normalize_optimal_angle(parallel + 90)
                angles.extend((parallel, perp))

    add_ring(survey_polygon)
    for obs in obstacles:
        if not obs.inclusion and isinstance(obs, PolygonObstacle) and len(obs.vertices) >= 3:
            add_ring(obs.vertices)
    return angles


def _candidate_sort_key(angle: int, result: PlanResult) -> tuple[float, float, int, int]:
    assert result.stats is not None
    return (
        round(result.stats.total_distance, 4),
        round(result.stats.transit_distance, 4),
        result.stats.waypoint_count,
        abs(angle),
    )


def _compute_min_coverage_threshold(
    candidates: list[tuple[int, EntryLocation, SurveyOptions, PlanResult]],
    opts: SurveyOptions,
    min_coverage_ratio: float = 0.95,
) -> float:
    if not candidates:
        return 0.0
    ratio = max(0.0, min(1.0, float(min_coverage_ratio)))
    if ratio <= 0.0:
        return 0.0

    peak_cov = max(rec[3].stats.coverage_distance for rec in candidates if rec[3].stats is not None)
    if peak_cov <= 0.0:
        return 0.0

    first_stats = candidates[0][3].stats
    eff_area = first_stats.effective_area_sqm if first_stats is not None else 0.0
    spacing = max(1e-3, float(opts.spacing or 20.0))
    refly_factor = 2.0 if opts.refly_90_degrees else 1.0
    expected_cov = (eff_area / spacing) * refly_factor if eff_area > 0.0 else peak_cov
    ref_cov = min(peak_cov, expected_cov if expected_cov > 0.0 else peak_cov)
    return ref_cov * ratio - 1e-6


def _select_coverage_qualified(
    candidates: list[tuple[int, EntryLocation, SurveyOptions, PlanResult]],
    opts: SurveyOptions,
    min_coverage_ratio: float = 0.95,
) -> list[tuple[int, EntryLocation, SurveyOptions, PlanResult]]:
    if not candidates:
        return []
    min_cov = _compute_min_coverage_threshold(candidates, opts, min_coverage_ratio)
    if min_cov <= 0.0:
        return candidates
    qualified = [rec for rec in candidates if rec[3].stats is not None and rec[3].stats.coverage_distance >= min_cov]
    return qualified if qualified else candidates


def optimize_survey(
    mission: MissionInput | None = None,
    *,
    survey_polygon: Sequence[GeoPoint | Sequence[float] | dict] | None = None,
    obstacles: Sequence[Obstacle] | None = None,
    options: SurveyOptions | None = None,
    coarse_step: int = 15,
    fine_radius: int = 7,
    fine_step: int = 1,
    optimize_entry: bool = True,
    clear_start_vertex: bool = False,
    min_coverage_ratio: float = 0.95,
) -> OptimizationResult:
    """Automatically search grid angles (and entry corner when unpinned) for the shortest valid route."""
    if mission is not None:
        raw_poly = [coerce_geo_point(p) for p in mission.survey_polygon]
        obs_list = list(mission.obstacles)
        base_opts = options if options is not None else mission.options
    else:
        raw_poly = [coerce_geo_point(p) for p in (survey_polygon or [])]
        obs_list = list(obstacles or [])
        base_opts = options if options is not None else SurveyOptions()

    c_step = max(1, round(float(coarse_step)))
    f_rad = max(0, round(float(fine_radius)))
    f_step = max(1, round(float(fine_step)))

    base_single_opts = replace(base_opts, auto_optimize=False)
    effective_opts = replace(
        base_single_opts,
        start_vertex_index=None if clear_start_vertex else base_single_opts.start_vertex_index,
        optimize_order=True,
    )

    baseline = _plan_survey_single(raw_poly, obs_list, base_single_opts)
    baseline_dist = (
        baseline.stats.total_distance
        if baseline.ok and baseline.stats is not None and baseline.stats.transect_count > 0
        else None
    )
    default_entry = EntryLocation(int(effective_opts.entry_point) % 4)

    if len(raw_poly) < 3:
        return OptimizationResult(
            ok=False,
            result=baseline,
            best_angle=float(_normalize_optimal_angle(base_opts.grid_angle)),
            best_entry_point=default_entry,
            best_options=effective_opts,
            baseline_distance=None,
            evaluated_candidates=1,
        )

    eval_cache: dict[tuple[int, int], tuple[int, EntryLocation, SurveyOptions, PlanResult]] = {}
    valid_candidates: list[tuple[int, EntryLocation, SurveyOptions, PlanResult]] = []

    def evaluate(angle_deg: float, entry_point: int) -> tuple[int, EntryLocation, SurveyOptions, PlanResult]:
        norm_angle = _normalize_optimal_angle(angle_deg)
        norm_entry = EntryLocation(int(entry_point) % 4)
        key = (norm_angle, int(norm_entry))
        if key in eval_cache:
            return eval_cache[key]
        cand_opts = replace(
            effective_opts,
            grid_angle=float(norm_angle),
            entry_point=norm_entry,
            auto_optimize=False,
        )
        res = _plan_survey_single(raw_poly, obs_list, cand_opts)
        rec = (norm_angle, norm_entry, cand_opts, res)
        eval_cache[key] = rec
        if res.ok and res.stats is not None and res.stats.transect_count > 0 and res.stats.coverage_distance > 0:
            valid_candidates.append(rec)
        return rec

    # Phase 1: Coarse angle sweep + survey & obstacle edge directions
    coarse_set: set[int] = {_normalize_optimal_angle(base_opts.grid_angle), 0, 90}
    a = -90 + c_step
    while a <= 90:
        coarse_set.add(_normalize_optimal_angle(a))
        a += c_step
    for edge_ang in _collect_geometry_edge_angles(raw_poly, obs_list):
        coarse_set.add(edge_ang)

    for ang in sorted(coarse_set):
        evaluate(ang, int(default_entry))

    # Phase 2: Fine 1-degree refinement around top 2 distinct coverage-qualified coarse winners
    if valid_candidates and f_rad > 0:
        qualified_coarse = _select_coverage_qualified(valid_candidates, effective_opts, min_coverage_ratio)
        sorted_coarse = sorted(qualified_coarse, key=lambda rec: _candidate_sort_key(rec[0], rec[3]))
        centers = [sorted_coarse[0][0]]
        for rec in sorted_coarse[1:]:
            if len(centers) >= 2:
                break
            if _circular_angle_diff_deg(rec[0], centers[0]) >= 5.0:
                centers.append(rec[0])
        for idx, center in enumerate(centers):
            rad = f_rad if idx == 0 else min(4, f_rad)
            for d in range(-rad, rad + 1, f_step):
                evaluate(center + d, int(default_entry))

    # Phase 3: Entry corner refinement when start corner isn't pinned and Home doesn't lock entry
    has_valid_start = (
        effective_opts.start_vertex_index is not None
        and 0 <= effective_opts.start_vertex_index < len(raw_poly)
    )
    home_controls_entry = bool(effective_opts.home_position is not None and effective_opts.route_approach)
    if optimize_entry and not has_valid_start and not home_controls_entry and valid_candidates:
        qualified_refined = _select_coverage_qualified(valid_candidates, effective_opts, min_coverage_ratio)
        sorted_refined = sorted(qualified_refined, key=lambda rec: _candidate_sort_key(rec[0], rec[3]))
        top_angles: list[int] = []
        for rec in sorted_refined:
            if rec[0] not in top_angles:
                top_angles.append(rec[0])
                if len(top_angles) >= 2:
                    break
        for ang in top_angles:
            for entry in range(4):
                evaluate(ang, entry)

    if not valid_candidates:
        return OptimizationResult(
            ok=False,
            result=baseline,
            best_angle=float(_normalize_optimal_angle(base_opts.grid_angle)),
            best_entry_point=default_entry,
            best_options=effective_opts,
            baseline_distance=baseline_dist,
            evaluated_candidates=len(eval_cache),
        )

    final_min_cov = _compute_min_coverage_threshold(valid_candidates, effective_opts, min_coverage_ratio)
    final_pool = _select_coverage_qualified(valid_candidates, effective_opts, min_coverage_ratio)
    best = min(final_pool, key=lambda rec: _candidate_sort_key(rec[0], rec[3]))
    best_angle, best_entry, best_opts, best_res = best

    baseline_qualifies = (
        baseline.ok
        and baseline.stats is not None
        and not clear_start_vertex
        and baseline.stats.coverage_distance >= final_min_cov
    )
    if (
        baseline_qualifies
        and baseline.stats is not None
        and best_res.stats is not None
        and baseline.stats.total_distance + 1e-4 < best_res.stats.total_distance
    ):
        best_angle = _normalize_optimal_angle(base_opts.grid_angle)
        best_entry = default_entry
        best_opts = base_single_opts  # the exact angle of this result, not the rounded one
        best_res = baseline

    best_dist = best_res.stats.total_distance if best_res.stats is not None else 0.0
    improvement_meters = (
        baseline_dist - best_dist if baseline_dist is not None and baseline_dist > best_dist + 0.05 else 0.0
    )
    improvement_pct = (
        (improvement_meters / baseline_dist) * 100.0 if baseline_dist and improvement_meters > 0.0 else 0.0
    )

    stamped_result = replace(
        best_res,
        auto_optimized=True,
        optimal_angle=float(best_angle),
        evaluated_candidates=len(eval_cache),
    )
    stamped_opts = replace(best_opts, auto_optimize=True)

    return OptimizationResult(
        ok=True,
        result=stamped_result,
        best_angle=float(best_angle),
        best_entry_point=best_entry,
        best_options=stamped_opts,
        baseline_distance=baseline_dist,
        improvement_meters=improvement_meters,
        improvement_percent=improvement_pct,
        evaluated_candidates=len(eval_cache),
    )


def plan_survey(
    mission: MissionInput | None = None,
    *,
    survey_polygon: Sequence[GeoPoint | Sequence[float] | dict] | None = None,
    obstacles: Sequence[Obstacle] | None = None,
    options: SurveyOptions | None = None,
) -> PlanResult:
    """Plan an obstacle-avoiding UAV survey mission.

    Accepts either a `MissionInput` object or keyword arguments (`survey_polygon`, `obstacles`, `options`).
    When ``options.auto_optimize`` is True, automatically searches for the shortest-distance grid angle
    (and entry corner if no ``start_vertex_index`` is pinned).
    """
    if mission is not None:
        raw_poly = [coerce_geo_point(p) for p in mission.survey_polygon]
        obs_list = list(mission.obstacles)
        opts = options if options is not None else mission.options
    else:
        raw_poly = [coerce_geo_point(p) for p in (survey_polygon or [])]
        obs_list = list(obstacles or [])
        opts = options if options is not None else SurveyOptions()

    if opts.auto_optimize:
        opt = optimize_survey(survey_polygon=raw_poly, obstacles=obs_list, options=opts)
        return opt.result

    return _plan_survey_single(raw_poly, obs_list, opts)


# =========================================================================
# Simulation Track Builder & Sampler
# =========================================================================


def build_simulation_track(result: PlanResult, options: SurveyOptions | None = None) -> SimulationTrack | None:
    """Build a time-parameterized simulation track from a PlanResult."""
    if not result.ok or len(result.waypoints) < 2:
        return None
    opts = options if options is not None else SurveyOptions()
    speed = max(0.5, float(opts.speed or 6.0))
    home = coerce_geo_point(opts.home_position) if opts.home_position is not None else None

    raw_points: list[tuple[GeoPoint, str, int, CoordType, str]] = []
    first_wp = result.waypoints[0]
    last_wp = result.waypoints[-1]

    if home is not None and opts.route_approach and geo_distance(home, first_wp.coord) > 0.05:
        raw_points.append((home, "Home", 0, CoordType.INTERIOR, "home-start"))

    first_body = 0
    while first_body < len(result.waypoints) and result.waypoints[first_body].coord_type == CoordType.INTERIOR:
        first_body += 1
    last_body = len(result.waypoints) - 1
    while last_body >= 0 and result.waypoints[last_body].coord_type == CoordType.INTERIOR:
        last_body -= 1

    for i, wp in enumerate(result.waypoints):
        role = "approach-wp" if i < first_body else ("return-wp" if i > last_body else "waypoint")
        raw_points.append((wp.coord, f"WP {wp.seq}", wp.seq, wp.coord_type, role))

    if home is not None and opts.route_return and geo_distance(last_wp.coord, home) > 0.05:
        raw_points.append((home, "Home (RTL)", last_wp.seq + 1, CoordType.INTERIOR, "home-end"))

    if len(raw_points) < 2:
        return None

    points: list[SimulationPoint] = []
    legs: list[SimulationLeg] = []
    cum_dist = 0.0
    cum_time = 0.0
    in_coverage = False

    for i, (coord, label, seq, ctype, role) in enumerate(raw_points):
        if i == 0:
            hold = 1.0 if (opts.hover_and_capture and ctype == CoordType.SURVEY_ENTRY) else 0.0
            points.append(
                SimulationPoint(
                    index=0,
                    coord=coord,
                    label=label,
                    seq=seq,
                    coord_type=ctype,
                    role=role,
                    cumulative_distance=0.0,
                    arrival_time=0.0,
                    departure_time=hold,
                    hold_seconds=hold,
                )
            )
            cum_time += hold
        else:
            prev = points[-1]
            dist = geo_distance(prev.coord, coord)
            bearing = geo_azimuth(prev.coord, coord) if dist > 1e-4 else (legs[-1].bearing if legs else 0.0)
            travel_time = dist / speed

            if prev.role in ("home-start", "approach-wp") or role == "approach-wp":
                phase = "approach"
            elif role in ("home-end", "return-wp") or prev.role == "return-wp":
                phase = "return"
            elif in_coverage and ctype in (CoordType.SURVEY_EXIT, CoordType.INTERIOR_HOVER_TRIGGER):
                phase = "coverage"
            elif (prev.coord_type == CoordType.TURNAROUND and ctype == CoordType.SURVEY_ENTRY) or (
                prev.coord_type == CoordType.SURVEY_EXIT and ctype == CoordType.TURNAROUND
            ):
                phase = "turnaround"
            else:
                phase = "detour"

            start_dist = cum_dist
            start_time = cum_time
            cum_dist += dist
            cum_time += travel_time

            is_capture = opts.hover_and_capture and ctype in (
                CoordType.SURVEY_ENTRY,
                CoordType.SURVEY_EXIT,
                CoordType.INTERIOR_HOVER_TRIGGER,
            )
            hold = 1.0 if is_capture else 0.0

            node = SimulationPoint(
                index=i,
                coord=coord,
                label=label,
                seq=seq,
                coord_type=ctype,
                role=role,
                cumulative_distance=cum_dist,
                arrival_time=cum_time,
                departure_time=cum_time + hold,
                hold_seconds=hold,
            )
            points.append(node)
            legs.append(
                SimulationLeg(
                    index=len(legs),
                    start=prev,
                    end=node,
                    distance=dist,
                    bearing=bearing,
                    phase=phase,
                    start_distance=start_dist,
                    end_distance=cum_dist,
                    start_time=start_time,
                    end_time=cum_time,
                )
            )
            cum_time += hold

        if ctype == CoordType.SURVEY_ENTRY:
            in_coverage = True
        elif ctype == CoordType.SURVEY_EXIT:
            in_coverage = False

    return SimulationTrack(points=points, legs=legs, speed=speed, total_distance=cum_dist, total_time=cum_time)


def sample_simulation_track(track: SimulationTrack, elapsed_seconds: float) -> SimulationSample | None:
    """Sample instantaneous vehicle position, heading, and phase at a given mission time."""
    if not track.legs:
        return None
    t_sec = max(0.0, min(track.total_time, float(elapsed_seconds)))

    for i, pt in enumerate(track.points):
        if pt.hold_seconds > 0.0 and pt.arrival_time <= t_sec < pt.departure_time:
            leg_ref = track.legs[i] if i < len(track.legs) else track.legs[-1]
            return SimulationSample(
                coord=pt.coord,
                bearing=leg_ref.bearing,
                phase="hover",
                holding=True,
                leg_index=min(i, len(track.legs) - 1),
                leg=leg_ref,
                leg_progress=0.0 if i < len(track.legs) else 1.0,
                traveled_distance=pt.cumulative_distance,
                elapsed_time=t_sec,
                progress=t_sec / track.total_time if track.total_time > 0.0 else 0.0,
                from_point=pt,
                to_point=pt,
            )

    active_leg = track.legs[-1]
    for leg in track.legs:
        if t_sec <= leg.end_time + 1e-9:
            active_leg = leg
            break

    dur = active_leg.end_time - active_leg.start_time
    frac = max(0.0, min(1.0, (t_sec - active_leg.start_time) / dur)) if dur > 1e-9 else 1.0
    if active_leg.distance > 0.01:
        coord = geo_at_distance_and_azimuth(active_leg.start.coord, active_leg.distance * frac, active_leg.bearing)
    else:
        coord = GeoPoint(
            lat=active_leg.start.coord.lat + (active_leg.end.coord.lat - active_leg.start.coord.lat) * frac,
            lon=active_leg.start.coord.lon + (active_leg.end.coord.lon - active_leg.start.coord.lon) * frac,
        )

    return SimulationSample(
        coord=coord,
        bearing=active_leg.bearing,
        phase=active_leg.phase,
        holding=False,
        leg_index=active_leg.index,
        leg=active_leg,
        leg_progress=frac,
        traveled_distance=active_leg.start_distance + active_leg.distance * frac,
        elapsed_time=t_sec,
        progress=t_sec / track.total_time if track.total_time > 0.0 else 1.0,
        from_point=active_leg.start,
        to_point=active_leg.end,
    )


# =========================================================================
# Camera Overlap / GSD Footprint Calculator
# =========================================================================

CAMERA_PRESETS: dict[str, CameraPreset] = {
    "mavic3e": CameraPreset(
        id="mavic3e",
        name="DJI Mavic 3 Enterprise (M3E)",
        sensor_width_mm=17.3,
        sensor_height_mm=13.0,
        focal_length_mm=12.29,
        image_width_px=5280,
        image_height_px=3956,
        dji_profile="mavic3e",
    ),
    "p4rtk": CameraPreset(
        id="p4rtk",
        name="DJI Phantom 4 RTK",
        sensor_width_mm=13.2,
        sensor_height_mm=8.8,
        focal_length_mm=8.8,
        image_width_px=5472,
        image_height_px=3648,
        dji_profile="mavic3e",
    ),
    "matrice30": CameraPreset(
        id="matrice30",
        name="DJI Matrice 30 Wide",
        sensor_width_mm=6.4,
        sensor_height_mm=4.8,
        focal_length_mm=4.5,
        image_width_px=4000,
        image_height_px=3000,
        dji_profile="matrice30",
    ),
    "sony_rx1r2": CameraPreset(
        id="sony_rx1r2",
        name="Sony RX1R II (35mm FF)",
        sensor_width_mm=35.9,
        sensor_height_mm=24.0,
        focal_length_mm=35.0,
        image_width_px=7952,
        image_height_px=5304,
        dji_profile="m300_p1",
    ),
    "sony_a6000": CameraPreset(
        id="sony_a6000",
        name="Sony A6000 (20mm APS-C)",
        sensor_width_mm=23.5,
        sensor_height_mm=15.6,
        focal_length_mm=20.0,
        image_width_px=6000,
        image_height_px=4000,
        dji_profile="mavic3e",
    ),
}


def compute_camera_footprint(
    *,
    preset: str | None = None,
    altitude: float = 30.0,
    sensor_width_mm: float | None = None,
    sensor_height_mm: float | None = None,
    focal_length_mm: float | None = None,
    image_width_px: int | None = None,
    image_height_px: int | None = None,
    front_overlap: float = 80.0,
    side_overlap: float = 70.0,
    landscape: bool = True,
) -> CameraFootprint:
    """Compute photogrammetry GSD, footprint dimensions, transect spacing, and trigger distance."""
    base = CAMERA_PRESETS.get(preset or "", CAMERA_PRESETS["mavic3e"])
    alt = max(1.0, float(altitude))
    sw = max(0.1, float(sensor_width_mm if sensor_width_mm is not None else base.sensor_width_mm))
    sh = max(0.1, float(sensor_height_mm if sensor_height_mm is not None else base.sensor_height_mm))
    fl = max(0.1, float(focal_length_mm if focal_length_mm is not None else base.focal_length_mm))
    iw = max(1, round(image_width_px if image_width_px is not None else base.image_width_px))
    ih = max(1, round(image_height_px if image_height_px is not None else base.image_height_px))
    f_ov = max(0.0, min(95.0, float(front_overlap)))
    s_ov = max(0.0, min(95.0, float(side_overlap)))

    across_sensor = sw if landscape else sh
    along_sensor = sh if landscape else sw
    footprint_w = (alt * across_sensor) / fl
    footprint_h = (alt * along_sensor) / fl
    gsd_cm = ((alt * sw) / (fl * iw)) * 100.0
    spacing_m = max(1.0, footprint_w * (1.0 - s_ov / 100.0))
    trigger_m = max(1.0, footprint_h * (1.0 - f_ov / 100.0))

    return CameraFootprint(
        preset=preset or base.id,
        altitude=alt,
        sensor_width_mm=sw,
        sensor_height_mm=sh,
        focal_length_mm=fl,
        image_width_px=iw,
        image_height_px=ih,
        front_overlap=f_ov,
        side_overlap=s_ov,
        landscape=bool(landscape),
        footprint_width_m=round(footprint_w, 2),
        footprint_height_m=round(footprint_h, 2),
        gsd_cm_per_px=round(gsd_cm, 2),
        spacing=round(spacing_m, 1),
        trigger_distance=round(trigger_m, 1),
    )


# =========================================================================
# Multi-Battery Mission Splitter (Obstacle-Aware Swap Return & Resume Legs)
# =========================================================================

BATTERY_PALETTE: tuple[str, ...] = (
    "#facc15",
    "#fb923c",
    "#4ade80",
    "#f472b6",
    "#a78bfa",
    "#34d399",
    "#f87171",
    "#60a5fa",
)


def _polyline_geo_dist(coords: Sequence[GeoPoint]) -> float:
    total = 0.0
    for i in range(1, len(coords)):
        total += geo_distance(coords[i - 1], coords[i])
    return total


def _build_swap_obstacle_planner(
    survey_polygon: Sequence[GeoPoint],
    obstacles: Sequence[Obstacle],
    home_coord: GeoPoint,
    extra_coords: Sequence[GeoPoint],
    options: SurveyOptions,
) -> tuple[LocalProjection, SurveyPathPlanner] | None:
    valid_obs = [o for o in obstacles if not o.inclusion]
    if not valid_obs or len(survey_polygon) < 3:
        return None
    proj = LocalProjection(survey_polygon[0])
    # Use the same buffers as plan_survey, or a transect end could lie inside one of them.
    margin = max(0.0, float(options.clearance)) + ROUTING_TOLERANCE
    obstacle_area = _build_exclusion_areas(valid_obs, proj, options.grid_angle, options.clearance)
    if obstacle_area.is_empty:
        return None

    minx, miny, maxx, maxy = obstacle_area.bounds
    for c in (*survey_polygon, *extra_coords, home_coord):
        p = proj.to_local(c)
        minx = min(minx, p[0])
        maxx = max(maxx, p[0])
        miny = min(miny, p[1])
        maxy = max(maxy, p[1])

    pad = margin + 10.0
    flight_area = box(minx - pad, miny - pad, maxx + pad, maxy + pad)
    free_area = make_valid(flight_area.difference(obstacle_area))
    if free_area.is_empty:
        return None
    return proj, SurveyPathPlanner(free_area)


def _route_between_coords(
    swap_ctx: tuple[LocalProjection, SurveyPathPlanner] | None,
    from_coord: GeoPoint,
    to_coord: GeoPoint,
) -> list[GeoPoint]:
    """Return an empty path when no safe one exists."""
    if geo_distance(from_coord, to_coord) < 0.25:
        return [from_coord, to_coord]
    if swap_ctx is not None:
        proj, planner = swap_ctx
        path = planner.shortest_path(proj.to_local(from_coord), proj.to_local(to_coord))
        return [proj.to_geo(p) for p in path]
    return [from_coord, to_coord]


def split_mission_by_battery(
    result: PlanResult,
    *,
    survey_polygon: Sequence[GeoPoint] = (),
    obstacles: Sequence[Obstacle] = (),
    options: SurveyOptions | None = None,
    max_flight_time_sec: float = 900.0,
    reserve_percent: float = 20.0,
) -> BatterySplitResult:
    """Split a planned mission across multiple batteries with obstacle-avoiding swap legs."""
    max_sec = max(60.0, float(max_flight_time_sec))
    res_pct = max(0.0, min(60.0, float(reserve_percent)))
    usable_sec = max_sec * (1.0 - res_pct / 100.0)

    if not result.ok or not result.transects or not result.waypoints:
        return BatterySplitResult(
            ok=False,
            battery_count=0,
            max_flight_time_sec=max_sec,
            reserve_percent=res_pct,
            usable_time_sec=usable_sec,
            missions=[],
        )

    opts = options or SurveyOptions()
    speed = max(0.5, float(opts.speed))
    altitude = max(1.0, float(opts.altitude))
    trigger_dist = max(0.0, float(opts.trigger_distance))
    hover_mode = bool(opts.hover_and_capture)
    home = opts.home_position if opts.home_position is not None else result.waypoints[0].coord
    use_home_legs = opts.home_position is not None

    sample_coords = [w.coord for w in result.waypoints]
    swap_ctx = _build_swap_obstacle_planner(survey_polygon, obstacles, home, sample_coords, opts)

    raw_transects = [list(tr) for tr in result.transects]
    # Home and entry are endpoints. Only intermediate nodes were prepended.
    raw_transects[0] = raw_transects[0][max(0, len(result.approach_points) - 2):]

    units: list[dict] = []
    for tr in raw_transects:
        last_core = len(tr) - 1
        for i in range(len(tr) - 1, -1, -1):
            if tr[i][1] != CoordType.INTERIOR:
                last_core = i
                break
        core = tr[: last_core + 1]
        trailing = tr[last_core + 1 :]
        core_dist = 0.0
        core_hover = 2 if hover_mode else 0
        for i, (c, ct) in enumerate(core):
            if ct == CoordType.INTERIOR_HOVER_TRIGGER:
                core_hover += 1
            if i > 0:
                core_dist += geo_distance(core[i - 1][0], c)
        units.append(
            {
                "core": core,
                "trailing": trailing,
                "entry": core[0][0],
                "exit": core[-1][0],
                "core_dist": core_dist,
                "core_hover": core_hover,
            }
        )

    groups: list[dict] = []
    cur_group: list[dict] = []
    cur_dist = 0.0
    cur_hover = 0
    cur_approach: list[GeoPoint] = []

    for unit in units:
        if not cur_group:
            cur_approach = _route_between_coords(swap_ctx, home, unit["entry"])
            cur_dist = (_polyline_geo_dist(cur_approach) if use_home_legs else 0.0) + unit["core_dist"]
            cur_hover = unit["core_hover"]
            cur_group = [unit]
            continue

        prev_unit = cur_group[-1]
        link_coords = [prev_unit["exit"], *(c for c, _ in prev_unit["trailing"]), unit["entry"]]
        link_dist = _polyline_geo_dist(link_coords)
        ret_path = _route_between_coords(swap_ctx, unit["exit"], home)
        ret_dist = _polyline_geo_dist(ret_path) if use_home_legs else 0.0

        projected_dist = cur_dist + link_dist + unit["core_dist"] + ret_dist
        projected_time = projected_dist / speed + cur_hover + unit["core_hover"]

        if projected_time > usable_sec:
            groups.append(
                {
                    "units": cur_group,
                    "approach": cur_approach,
                    "ret": _route_between_coords(swap_ctx, prev_unit["exit"], home),
                }
            )
            cur_approach = _route_between_coords(swap_ctx, home, unit["entry"])
            cur_dist = (_polyline_geo_dist(cur_approach) if use_home_legs else 0.0) + unit["core_dist"]
            cur_hover = unit["core_hover"]
            cur_group = [unit]
        else:
            cur_dist += link_dist + unit["core_dist"]
            cur_hover += unit["core_hover"]
            cur_group.append(unit)

    if cur_group:
        groups.append(
            {
                "units": cur_group,
                "approach": cur_approach,
                "ret": _route_between_coords(swap_ctx, cur_group[-1]["exit"], home),
            }
        )

    total_batteries = len(groups)
    if any(
        ((use_home_legs or i > 0) and not grp["approach"])
        or ((use_home_legs or i < total_batteries - 1) and not grp["ret"])
        for i, grp in enumerate(groups)
    ):
        return BatterySplitResult(
            ok=False,
            battery_count=0,
            max_flight_time_sec=max_sec,
            reserve_percent=res_pct,
            usable_time_sec=usable_sec,
            missions=[],
        )
    missions: list[BatteryMissionPart] = []

    for g_idx, grp in enumerate(groups):
        transects: list[list[tuple[GeoPoint, CoordType]]] = []
        approach_pts = grp["approach"][1:-1] if (use_home_legs or g_idx > 0) else []
        departure_pts = grp["ret"][1:-1] if (use_home_legs or g_idx < total_batteries - 1) else []

        grp_units = grp["units"]
        for u_idx, u in enumerate(grp_units):
            tr = list(u["core"])
            if u_idx == 0 and approach_pts:
                tr = [(p, CoordType.INTERIOR) for p in approach_pts] + tr
            if u_idx < len(grp_units) - 1 and u["trailing"]:
                tr.extend(u["trailing"])
            if u_idx == len(grp_units) - 1 and departure_pts:
                tr.extend((p, CoordType.INTERIOR) for p in departure_pts)
            transects.append(tr)

        waypoints: list[PlannedWaypoint] = []
        cov_segs: list[tuple[GeoPoint, GeoPoint]] = []
        trans_segs: list[tuple[GeoPoint, GeoPoint]] = []
        seq = 1
        total_dist = 0.0
        cov_dist = 0.0
        transit_dist = 0.0
        hover_shots = 0
        prev_wp: PlannedWaypoint | None = None
        in_cov = False

        for ti, tr in enumerate(transects):
            for coord, ctype in tr:
                wp = PlannedWaypoint(seq=seq, coord=coord, coord_type=ctype, transect_index=ti, altitude=altitude)
                seq += 1
                waypoints.append(wp)
                if ctype == CoordType.INTERIOR_HOVER_TRIGGER:
                    hover_shots += 1
                if prev_wp is not None:
                    d = geo_distance(prev_wp.coord, wp.coord)
                    total_dist += d
                    if in_cov:
                        cov_dist += d
                        cov_segs.append((prev_wp.coord, wp.coord))
                    else:
                        transit_dist += d
                        trans_segs.append((prev_wp.coord, wp.coord))
                if ctype == CoordType.SURVEY_ENTRY:
                    in_cov = True
                elif ctype == CoordType.SURVEY_EXIT:
                    in_cov = False
                prev_wp = wp

        transition_dist = 0.0
        if (use_home_legs or g_idx > 0) and waypoints:
            d_start = geo_distance(home, waypoints[0].coord)
            if d_start > 0.05:
                transition_dist += d_start
        if (use_home_legs or g_idx < total_batteries - 1) and waypoints:
            d_end = geo_distance(waypoints[-1].coord, home)
            if d_end > 0.05:
                transition_dist += d_end
        total_dist += transition_dist
        transit_dist += transition_dist

        hover_delay = float(hover_shots + len(transects) * 2) if hover_mode else 0.0
        est_time = total_dist / speed + hover_delay
        if est_time > usable_sec + 1e-6:
            return BatterySplitResult(False, 0, max_sec, res_pct, usable_sec, [])
        if hover_mode:
            cam_shots = hover_shots + len(transects) * 2
        elif trigger_dist > 0.0:
            cam_shots = int(cov_dist // trigger_dist) + len(transects)
        else:
            cam_shots = 0

        part_stats = PlanStats(
            transect_count=len(transects),
            waypoint_count=len(waypoints),
            total_distance=total_dist,
            coverage_distance=cov_dist,
            transit_distance=transit_dist,
            transition_distance=transition_dist,
            raw_survey_area_sqm=result.stats.raw_survey_area_sqm if result.stats else 0.0,
            survey_area_sqm=result.stats.survey_area_sqm if result.stats else 0.0,
            effective_area_sqm=result.stats.effective_area_sqm if result.stats else 0.0,
            camera_shots=cam_shots,
            hover_delay_seconds=hover_delay,
            estimated_time_seconds=est_time,
        )
        part_result = PlanResult(
            ok=True,
            obstacle_avoidance_active=result.obstacle_avoidance_active,
            transects=transects,
            waypoints=waypoints,
            coverage_segments=cov_segs,
            transit_segments=trans_segs,
            approach_points=approach_pts,
            departure_points=departure_pts,
            expanded_obstacle_rings=list(result.expanded_obstacle_rings),
            effective_survey_rings=list(result.effective_survey_rings),
            adjusted_vertices=list(result.adjusted_vertices),
            boundary_adjusted=result.boundary_adjusted,
            start_vertex_index=result.start_vertex_index,
            auto_optimized=result.auto_optimized,
            optimal_angle=result.optimal_angle,
            evaluated_candidates=result.evaluated_candidates,
            stats=part_stats,
        )
        missions.append(
            BatteryMissionPart(
                index=g_idx + 1,
                color=BATTERY_PALETTE[g_idx % len(BATTERY_PALETTE)],
                home_position=home,
                result=part_result,
                transects=transects,
                waypoints=waypoints,
                coverage_segments=cov_segs,
                transit_segments=trans_segs,
                approach_points=approach_pts,
                departure_points=departure_pts,
                total_distance=total_dist,
                coverage_distance=cov_dist,
                estimated_time_seconds=est_time,
                waypoint_count=len(waypoints),
                transect_count=len(transects),
                camera_shots=cam_shots,
            )
        )

    return BatterySplitResult(
        ok=True,
        battery_count=len(missions),
        max_flight_time_sec=max_sec,
        reserve_percent=res_pct,
        usable_time_sec=usable_sec,
        missions=missions,
    )
