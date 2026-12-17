/*
 * Survey Obstacle Planner — Standalone JavaScript port of QGroundControl's
 * SurveyComplexItem obstacle-avoidance algorithm (SurveyPathPlanner):
 *   - WGS84 Local Cartesian (NED) projection
 *   - 2D CSG boolean area operations via ClipperLib (union, difference, miter offset)
 *   - Circumscribed octagon approximation for circular exclusion fences
 *   - Parametric line clipping against multi-ring areas with holes
 *   - Lazy visibility graph + Dijkstra shortest path in free space
 *   - Bounded 2-opt segment order optimization with Euclidean lower-bound pruning
 *   - Approach & departure (including planned RTL) obstacle transition routing
 *   - KML 2.2, QGC .plan, and GeoJSON export + KML polygon import
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    const ClipperLib = require('./vendor/clipper.js');
    let SurveyLocales = null;
    try {
      SurveyLocales = require('./locales/bundle.js');
    } catch {
      SurveyLocales = null;
    }
    module.exports = factory(ClipperLib, SurveyLocales);
  } else {
    root.SurveyObstaclePlanner = factory(root.ClipperLib, root.SurveyLocales || null);
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function (ClipperLib, SurveyLocales) {
  'use strict';

  const GEOMETRY_TOLERANCE = 1e-4; // 0.1 mm (20x above Clipper 1e-5 m quantization)
  const DEFAULT_OBSTACLE_CLEARANCE = 2.0;
  const ROUTING_TOLERANCE = 0.1;
  const CIRCLE_SIDES = 8;
  const MAX_TRANSECT_COUNT = 1000;
  const CLIPPER_SCALE = 1e5; // 0.01 mm integer grid

  const CoordType = Object.freeze({
    Interior: 'interior',
    InteriorHoverTrigger: 'interiorHoverTrigger',
    SurveyEntry: 'surveyEntry',
    SurveyExit: 'surveyExit',
    Turnaround: 'turnaround',
  });

  const EntryLocation = Object.freeze({
    TopLeft: 0,
    TopRight: 1,
    BottomLeft: 2,
    BottomRight: 3,
  });

  // =========================================================================
  // WGS84 Local Cartesian (NED) Projection (matches GeographicLib::LocalCartesian)
  // =========================================================================

  const WGS84_A = 6378137.0;
  const WGS84_F = 1.0 / 298.257223563;
  const WGS84_E2 = WGS84_F * (2.0 - WGS84_F);
  const WGS84_B = WGS84_A * (1.0 - WGS84_F);
  const DEG_TO_RAD = Math.PI / 180.0;
  const RAD_TO_DEG = 180.0 / Math.PI;

  function geodeticToEcef(latDeg, lonDeg, alt = 0) {
    const lat = latDeg * DEG_TO_RAD;
    const lon = lonDeg * DEG_TO_RAD;
    const sinLat = Math.sin(lat);
    const cosLat = Math.cos(lat);
    const sinLon = Math.sin(lon);
    const cosLon = Math.cos(lon);
    const N = WGS84_A / Math.sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
    return {
      X: (N + alt) * cosLat * cosLon,
      Y: (N + alt) * cosLat * sinLon,
      Z: (N * (1.0 - WGS84_E2) + alt) * sinLat,
    };
  }

  function ecefToGeodetic(X, Y, Z) {
    const lon = Math.atan2(Y, X);
    const p = Math.hypot(X, Y);
    if (p < 1e-12) {
      const lat = Z >= 0 ? Math.PI / 2 : -Math.PI / 2;
      const alt = Math.abs(Z) - WGS84_B;
      return { lat: lat * RAD_TO_DEG, lon: lon * RAD_TO_DEG, alt };
    }
    const ep2 = (WGS84_A * WGS84_A - WGS84_B * WGS84_B) / (WGS84_B * WGS84_B);
    const theta = Math.atan2(Z * WGS84_A, p * WGS84_B);
    const sinT = Math.sin(theta);
    const cosT = Math.cos(theta);
    let lat = Math.atan2(
      Z + ep2 * WGS84_B * sinT * sinT * sinT,
      p - WGS84_E2 * WGS84_A * cosT * cosT * cosT
    );
    // 2 Newton refinements for sub-nanometer accuracy
    for (let i = 0; i < 2; ++i) {
      const sinLat = Math.sin(lat);
      const N = WGS84_A / Math.sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
      lat = Math.atan2(Z + WGS84_E2 * N * sinLat, p);
    }
    const sinLat = Math.sin(lat);
    const cosLat = Math.cos(lat);
    const N = WGS84_A / Math.sqrt(1.0 - WGS84_E2 * sinLat * sinLat);
    const alt = Math.abs(cosLat) > 1e-10 ? p / cosLat - N : Math.abs(Z) / Math.abs(sinLat) - N * (1.0 - WGS84_E2);
    return { lat: lat * RAD_TO_DEG, lon: lon * RAD_TO_DEG, alt };
  }

  function makeLocalProjection(origin) {
    const lat0 = origin.lat * DEG_TO_RAD;
    const lon0 = origin.lon * DEG_TO_RAD;
    const sinLat = Math.sin(lat0);
    const cosLat = Math.cos(lat0);
    const sinLon = Math.sin(lon0);
    const cosLon = Math.cos(lon0);
    const refEcef = geodeticToEcef(origin.lat, origin.lon, 0);

    // Local point: { x: east, y: north } matching QPointF(east, north) in SurveyComplexItem.cc
    function toLocal(coord) {
      if (coord.lat === origin.lat && coord.lon === origin.lon) {
        return { x: 0, y: 0 };
      }
      const pt = geodeticToEcef(coord.lat, coord.lon, 0);
      const dx = pt.X - refEcef.X;
      const dy = pt.Y - refEcef.Y;
      const dz = pt.Z - refEcef.Z;
      const east = -sinLon * dx + cosLon * dy;
      const north = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz;
      return { x: east, y: north };
    }

    function toGeo(point) {
      const east = point.x;
      const north = point.y;
      const up = 0;
      const dx = -sinLon * east - sinLat * cosLon * north + cosLat * cosLon * up;
      const dy = cosLon * east - sinLat * sinLon * north + cosLat * sinLon * up;
      const dz = cosLat * north + sinLat * up;
      const geo = ecefToGeodetic(refEcef.X + dx, refEcef.Y + dy, refEcef.Z + dz);
      return { lat: geo.lat, lon: geo.lon };
    }

    return { toLocal, toGeo };
  }

  // Spherical / WGS84-mean-radius helpers matching QGeoCoordinate::distanceTo / azimuthTo / atDistanceAndAzimuth
  const EARTH_MEAN_RADIUS = 6371007.2;

  function geoDistance(a, b) {
    if (a.lat === b.lat && a.lon === b.lon) return 0;
    const lat1 = a.lat * DEG_TO_RAD;
    const lat2 = b.lat * DEG_TO_RAD;
    const dLat = lat2 - lat1;
    const dLon = (b.lon - a.lon) * DEG_TO_RAD;
    const sLat = Math.sin(dLat * 0.5);
    const sLon = Math.sin(dLon * 0.5);
    const h = sLat * sLat + Math.cos(lat1) * Math.cos(lat2) * sLon * sLon;
    return 2.0 * EARTH_MEAN_RADIUS * Math.asin(Math.min(1.0, Math.sqrt(h)));
  }

  function geoAzimuth(a, b) {
    const lat1 = a.lat * DEG_TO_RAD;
    const lat2 = b.lat * DEG_TO_RAD;
    const dLon = (b.lon - a.lon) * DEG_TO_RAD;
    const y = Math.sin(dLon) * Math.cos(lat2);
    const x = Math.cos(lat1) * Math.sin(lat2) - Math.sin(lat1) * Math.cos(lat2) * Math.cos(dLon);
    let az = Math.atan2(y, x) * RAD_TO_DEG;
    if (az < 0) az += 360.0;
    return az;
  }

  function geoAtDistanceAndAzimuth(coord, distance, azimuthDeg) {
    const lat1 = coord.lat * DEG_TO_RAD;
    const lon1 = coord.lon * DEG_TO_RAD;
    const az = azimuthDeg * DEG_TO_RAD;
    const dr = distance / EARTH_MEAN_RADIUS;
    const sinLat1 = Math.sin(lat1);
    const cosLat1 = Math.cos(lat1);
    const sinDr = Math.sin(dr);
    const cosDr = Math.cos(dr);
    const lat2 = Math.asin(Math.max(-1, Math.min(1, sinLat1 * cosDr + cosLat1 * sinDr * Math.cos(az))));
    const lon2 = lon1 + Math.atan2(Math.sin(az) * sinDr * cosLat1, cosDr - sinLat1 * Math.sin(lat2));
    return { lat: lat2 * RAD_TO_DEG, lon: ((lon2 * RAD_TO_DEG + 540) % 360) - 180 };
  }

  function coordsEqual(a, b) {
    if (!a || !b) return false;
    return a.lat === b.lat && a.lon === b.lon;
  }

  // =========================================================================
  // 2D Vector & Segment Helpers
  // =========================================================================

  function ptDist(a, b) {
    return Math.hypot(b.x - a.x, b.y - a.y);
  }

  function ptSub(a, b) {
    return { x: a.x - b.x, y: a.y - b.y };
  }

  function ptAdd(a, b) {
    return { x: a.x + b.x, y: a.y + b.y };
  }

  function ptScale(a, s) {
    return { x: a.x * s, y: a.y * s };
  }

  function ptDot(a, b) {
    return a.x * b.x + a.y * b.y;
  }

  function ptCross(a, b) {
    return a.x * b.y - a.y * b.x;
  }

  function lineLen(line) {
    return ptDist(line.p1, line.p2);
  }

  function linePointAt(line, t) {
    return {
      x: line.p1.x + (line.p2.x - line.p1.x) * t,
      y: line.p1.y + (line.p2.y - line.p1.y) * t,
    };
  }

  // Matches QLineF::angle() in degrees [0, 360) in standard mathematical coordinates
  // Note: QLineF::angle() returns counterclockwise angle from +X in screen coords (Y-down -> -dy),
  // while our _adjustLineDirection only checks whether two parallel lines face the same vs opposite direction.
  function lineAngleDeg(line) {
    const dx = line.p2.x - line.p1.x;
    const dy = line.p2.y - line.p1.y;
    let deg = Math.atan2(-dy, dx) * RAD_TO_DEG;
    if (deg < 0) deg += 360.0;
    return deg;
  }

  function distanceToSegment(point, line) {
    const dir = ptSub(line.p2, line.p1);
    const lenSq = ptDot(dir, dir);
    const t = lenSq > 0 ? Math.max(0.0, Math.min(1.0, ptDot(ptSub(point, line.p1), dir) / lenSq)) : 0.0;
    return ptDist(point, linePointAt(line, t));
  }

  // Bounded segment-segment intersection (matches QLineF::intersects == BoundedIntersection)
  function segmentIntersection(l1, l2) {
    const r = ptSub(l1.p2, l1.p1);
    const s = ptSub(l2.p2, l2.p1);
    const denom = ptCross(r, s);
    if (Math.abs(denom) < 1e-12) {
      return null; // Parallel or collinear
    }
    const qp = ptSub(l2.p1, l1.p1);
    const t = ptCross(qp, s) / denom;
    const u = ptCross(qp, r) / denom;
    const eps = 1e-9;
    if (t >= -eps && t <= 1.0 + eps && u >= -eps && u <= 1.0 + eps) {
      const tc = Math.max(0.0, Math.min(1.0, t));
      return { point: linePointAt(l1, tc), t: tc };
    }
    return null;
  }

  // Matches SurveyComplexItem::_rotatePoint (angle in degrees, negated)
  function rotatePoint(point, origin, angleDeg) {
    const radians = (Math.PI / 180.0) * -angleDeg;
    const cosR = Math.cos(radians);
    const sinR = Math.sin(radians);
    const dx = point.x - origin.x;
    const dy = point.y - origin.y;
    return {
      x: dx * cosR - dy * sinR + origin.x,
      y: dx * sinR + dy * cosR + origin.y,
    };
  }

  function clampGridAngle90(gridAngle) {
    let angle = gridAngle;
    while (angle > 90.0) angle -= 180.0;
    while (angle < -90.0) angle += 180.0;
    return angle;
  }

  // =========================================================================
  // Clipper-backed 2D Area Engine (equivalent to Qt QPainterPath CSG)
  // =========================================================================

  function ringToClipperPath(ring) {
    const path = [];
    for (let i = 0; i < ring.length; ++i) {
      const p = ring[i];
      const X = Math.round(p.x * CLIPPER_SCALE);
      const Y = Math.round(p.y * CLIPPER_SCALE);
      if (path.length === 0 || path[path.length - 1].X !== X || path[path.length - 1].Y !== Y) {
        path.push({ X, Y });
      }
    }
    if (path.length > 1 && path[0].X === path[path.length - 1].X && path[0].Y === path[path.length - 1].Y) {
      path.pop();
    }
    if (path.length < 3) return null;
    if (ClipperLib.Clipper.Area(path) < 0) {
      path.reverse();
    }
    return path;
  }

  function clipperPathsToRings(paths) {
    const rings = [];
    for (const path of paths) {
      if (path.length < 3) continue;
      const ring = path.map((pt) => ({ x: pt.X / CLIPPER_SCALE, y: pt.Y / CLIPPER_SCALE }));
      rings.push(ring);
    }
    return rings;
  }

  class Area2D {
    // clipperPaths: Array of ClipperLib integer paths (outer rings positive area, holes negative area)
    constructor(clipperPaths = []) {
      this._paths = clipperPaths;
      this._rings = null;
      this._bbox = null;
    }

    static fromPolygon(ring) {
      const p = ringToClipperPath(ring);
      if (!p) return new Area2D([]);
      // Clean self-intersections via self-union
      const clipper = new ClipperLib.Clipper();
      clipper.AddPath(p, ClipperLib.PolyType.ptSubject, true);
      const solution = new ClipperLib.Paths();
      clipper.Execute(
        ClipperLib.ClipType.ctUnion,
        solution,
        ClipperLib.PolyFillType.pftNonZero,
        ClipperLib.PolyFillType.pftNonZero
      );
      return new Area2D(solution);
    }

    static fromOrientedPolygonPositive(ring) {
      const path = [];
      for (let i = 0; i < ring.length; ++i) {
        const p = ring[i];
        const X = Math.round(p.x * CLIPPER_SCALE);
        const Y = Math.round(p.y * CLIPPER_SCALE);
        if (path.length === 0 || path[path.length - 1].X !== X || path[path.length - 1].Y !== Y) {
          path.push({ X, Y });
        }
      }
      if (path.length > 1 && path[0].X === path[path.length - 1].X && path[0].Y === path[path.length - 1].Y) {
        path.pop();
      }
      if (path.length < 3) return new Area2D([]);
      const clipper = new ClipperLib.Clipper();
      clipper.AddPath(path, ClipperLib.PolyType.ptSubject, true);
      const solution = new ClipperLib.Paths();
      clipper.Execute(
        ClipperLib.ClipType.ctUnion,
        solution,
        ClipperLib.PolyFillType.pftPositive,
        ClipperLib.PolyFillType.pftPositive
      );
      return new Area2D(solution);
    }

    static fromRect(left, top, right, bottom) {
      return Area2D.fromPolygon([
        { x: left, y: top },
        { x: right, y: top },
        { x: right, y: bottom },
        { x: left, y: bottom },
      ]);
    }

    isEmpty() {
      return this._paths.length === 0;
    }

    rings() {
      if (!this._rings) {
        this._rings = clipperPathsToRings(this._paths);
      }
      return this._rings;
    }

    boundingRect() {
      if (this._bbox) return this._bbox;
      if (this.isEmpty()) return null;
      let minX = Infinity;
      let maxX = -Infinity;
      let minY = Infinity;
      let maxY = -Infinity;
      for (const ring of this.rings()) {
        for (const pt of ring) {
          if (pt.x < minX) minX = pt.x;
          if (pt.x > maxX) maxX = pt.x;
          if (pt.y < minY) minY = pt.y;
          if (pt.y > maxY) maxY = pt.y;
        }
      }
      this._bbox = { left: minX, right: maxX, top: minY, bottom: maxY };
      return this._bbox;
    }

    united(other) {
      if (this.isEmpty()) return other;
      if (other.isEmpty()) return this;
      const clipper = new ClipperLib.Clipper();
      clipper.AddPaths(this._paths, ClipperLib.PolyType.ptSubject, true);
      clipper.AddPaths(other._paths, ClipperLib.PolyType.ptClip, true);
      const solution = new ClipperLib.Paths();
      clipper.Execute(
        ClipperLib.ClipType.ctUnion,
        solution,
        ClipperLib.PolyFillType.pftNonZero,
        ClipperLib.PolyFillType.pftNonZero
      );
      return new Area2D(solution);
    }

    subtracted(other) {
      if (this.isEmpty() || other.isEmpty()) return this;
      const clipper = new ClipperLib.Clipper();
      clipper.AddPaths(this._paths, ClipperLib.PolyType.ptSubject, true);
      clipper.AddPaths(other._paths, ClipperLib.PolyType.ptClip, true);
      const solution = new ClipperLib.Paths();
      clipper.Execute(
        ClipperLib.ClipType.ctDifference,
        solution,
        ClipperLib.PolyFillType.pftNonZero,
        ClipperLib.PolyFillType.pftNonZero
      );
      return new Area2D(solution);
    }

    intersects(other) {
      if (this.isEmpty() || other.isEmpty()) return false;
      const clipper = new ClipperLib.Clipper();
      clipper.AddPaths(this._paths, ClipperLib.PolyType.ptSubject, true);
      clipper.AddPaths(other._paths, ClipperLib.PolyType.ptClip, true);
      const solution = new ClipperLib.Paths();
      clipper.Execute(
        ClipperLib.ClipType.ctIntersection,
        solution,
        ClipperLib.PolyFillType.pftNonZero,
        ClipperLib.PolyFillType.pftNonZero
      );
      return solution.length > 0;
    }

    // Equivalent to expandedArea(area, distance) using Qt::MiterJoin (default miterLimit = 2.0)
    expanded(distance) {
      if (distance <= 0 || this.isEmpty()) return this;
      const co = new ClipperLib.ClipperOffset(2.0, 0.25 * CLIPPER_SCALE);
      co.AddPaths(
        this._paths,
        ClipperLib.JoinType.jtMiter,
        ClipperLib.EndType.etClosedPolygon
      );
      const expandedPaths = new ClipperLib.Paths();
      co.Execute(expandedPaths, distance * CLIPPER_SCALE);
      return this.united(new Area2D(expandedPaths));
    }

    // Uniform inward shrink (negative offset) using miter joins
    shrunk(distance) {
      if (distance <= 0 || this.isEmpty()) return this;
      const co = new ClipperLib.ClipperOffset(2.5, 0.25 * CLIPPER_SCALE);
      co.AddPaths(
        this._paths,
        ClipperLib.JoinType.jtMiter,
        ClipperLib.EndType.etClosedPolygon
      );
      const shrunkPaths = new ClipperLib.Paths();
      co.Execute(shrunkPaths, -distance * CLIPPER_SCALE);
      return new Area2D(shrunkPaths);
    }

    // Exact point-in-multipolygon-with-holes check (even-odd parity over Clipper output rings)
    contains(point) {
      if (this.isEmpty()) return false;
      const pt = {
        X: Math.round(point.x * CLIPPER_SCALE),
        Y: Math.round(point.y * CLIPPER_SCALE),
      };
      let insideCount = 0;
      for (const path of this._paths) {
        const res = ClipperLib.Clipper.PointInPolygon(pt, path);
        if (res === -1) return true; // On boundary
        if (res === 1) insideCount++;
      }
      return (insideCount & 1) === 1;
    }

    totalAreaSqMeters() {
      let sum = 0;
      for (const path of this._paths) {
        sum += ClipperLib.Clipper.Area(path);
      }
      return Math.abs(sum) / (CLIPPER_SCALE * CLIPPER_SCALE);
    }
  }

  // =========================================================================
  // SurveyPathPlanner (Direct port of SurveyComplexItem.cc:73-336)
  // =========================================================================

  class SurveyPathPlanner {
    constructor(area) {
      this._area = area;
      this._edges = [];
      this._vertices = [];
      this._graph = [];
      this._graphBuilt = false;

      for (const ring of area.rings()) {
        const n = ring.length;
        for (let i = 0; i < n; ++i) {
          const p1 = ring[i];
          const p2 = ring[(i + 1) % n];
          if (ptDist(p1, p2) > GEOMETRY_TOLERANCE) {
            this._edges.push({ p1, p2 });
            if (!this._hasVertex(p1)) {
              this._vertices.push(p1);
            }
          }
        }
      }
    }

    _hasVertex(point) {
      for (let i = 0; i < this._vertices.length; ++i) {
        if (ptDist(this._vertices[i], point) < GEOMETRY_TOLERANCE) {
          return true;
        }
      }
      return false;
    }

    _contains(point) {
      if (this._area.contains(point)) {
        return true;
      }
      for (let i = 0; i < this._edges.length; ++i) {
        if (distanceToSegment(point, this._edges[i]) < GEOMETRY_TOLERANCE) {
          return true;
        }
      }
      return false;
    }

    clip(line) {
      const result = [];
      const direction = ptSub(line.p2, line.p1);
      const lengthSquared = ptDot(direction, direction);
      if (lengthSquared < GEOMETRY_TOLERANCE * GEOMETRY_TOLERANCE) {
        return result;
      }
      const parameters = [0.0, 1.0];
      const addParameter = (point) => {
        const t = ptDot(ptSub(point, line.p1), direction) / lengthSquared;
        if (t > 0.0 && t < 1.0) {
          parameters.push(t);
        }
      };

      for (let i = 0; i < this._edges.length; ++i) {
        const edge = this._edges[i];
        const hit = segmentIntersection(line, edge);
        if (hit) {
          addParameter(hit.point);
        } else {
          // Collinear edges have no unique intersection
          if (distanceToSegment(edge.p1, line) < GEOMETRY_TOLERANCE) {
            addParameter(edge.p1);
          }
          if (distanceToSegment(edge.p2, line) < GEOMETRY_TOLERANCE) {
            addParameter(edge.p2);
          }
        }
      }

      parameters.sort((a, b) => a - b);
      const len = Math.sqrt(lengthSquared);
      const parameterTolerance = GEOMETRY_TOLERANCE / len;
      const uniqueParams = [parameters[0]];
      for (let i = 1; i < parameters.length; ++i) {
        if (Math.abs(parameters[i] - uniqueParams[uniqueParams.length - 1]) >= parameterTolerance) {
          uniqueParams.push(parameters[i]);
        }
      }

      for (let i = 1; i < uniqueParams.length; ++i) {
        const mid = linePointAt(line, (uniqueParams[i - 1] + uniqueParams[i]) * 0.5);
        if (this._contains(mid)) {
          const part = {
            p1: linePointAt(line, uniqueParams[i - 1]),
            p2: linePointAt(line, uniqueParams[i]),
          };
          if (result.length > 0 && ptDist(result[result.length - 1].p2, part.p1) < GEOMETRY_TOLERANCE) {
            result[result.length - 1].p2 = part.p2;
          } else {
            result.push(part);
          }
        }
      }
      return result;
    }

    _clear(line) {
      if (lineLen(line) < GEOMETRY_TOLERANCE) {
        return this._contains(line.p1);
      }
      const parts = this.clip(line);
      return (
        parts.length === 1 &&
        ptDist(parts[0].p1, line.p1) < GEOMETRY_TOLERANCE &&
        ptDist(parts[0].p2, line.p2) < GEOMETRY_TOLERANCE
      );
    }

    _buildGraph() {
      const n = this._vertices.length;
      this._graph = Array.from({ length: n }, () => []);
      for (let i = 0; i < n; ++i) {
        for (let j = i + 1; j < n; ++j) {
          const line = { p1: this._vertices[i], p2: this._vertices[j] };
          if (this._clear(line)) {
            const len = lineLen(line);
            this._graph[i].push({ next: j, cost: len });
            this._graph[j].push({ next: i, cost: len });
          }
        }
      }
      this._graphBuilt = true;
    }

    shortestPath(start, end) {
      if (this._clear({ p1: start, p2: end })) {
        return [start, end];
      }
      if (!this._graphBuilt) {
        this._buildGraph();
      }
      const n = this._vertices.length;
      const distances = new Array(n).fill(Infinity);
      const toEnd = new Array(n).fill(Infinity);
      const previous = new Array(n).fill(-1);
      const visited = new Array(n).fill(false);

      for (let i = 0; i < n; ++i) {
        const fromStart = { p1: start, p2: this._vertices[i] };
        const toGoal = { p1: this._vertices[i], p2: end };
        if (this._clear(fromStart)) {
          distances[i] = lineLen(fromStart);
        }
        if (this._clear(toGoal)) {
          toEnd[i] = lineLen(toGoal);
        }
      }

      let bestDistance = Infinity;
      let goal = -1;
      for (let step = 0; step < n; ++step) {
        let current = -1;
        for (let i = 0; i < n; ++i) {
          if (!visited[i] && (current < 0 || distances[i] < distances[current])) {
            current = i;
          }
        }
        if (current < 0 || !Number.isFinite(distances[current]) || distances[current] >= bestDistance) {
          break;
        }
        visited[current] = true;
        if (distances[current] + toEnd[current] < bestDistance) {
          bestDistance = distances[current] + toEnd[current];
          goal = current;
        }
        const neighbors = this._graph[current];
        for (let k = 0; k < neighbors.length; ++k) {
          const { next, cost } = neighbors[k];
          if (distances[current] + cost < distances[next]) {
            distances[next] = distances[current] + cost;
            previous[next] = current;
          }
        }
      }

      if (goal < 0) {
        return [];
      }
      const result = [end];
      for (let idx = goal; idx >= 0; idx = previous[idx]) {
        result.unshift(this._vertices[idx]);
      }
      result.unshift(start);
      return result;
    }

    optimizeOrder(segments) {
      if (segments.length < 4) {
        return segments;
      }
      const order = [];
      const sweeps = [];
      let sweep = 0;
      for (let i = 0; i < segments.length; ++i) {
        order.push(i * 2);
        if (i > 0) {
          const prevVec = ptSub(segments[i - 1].coverage.p2, segments[i - 1].coverage.p1);
          const currVec = ptSub(segments[i].coverage.p2, segments[i].coverage.p1);
          if (Math.abs(ptDot(prevVec, currVec)) < 0.5 * lineLen(segments[i - 1].coverage) * lineLen(segments[i].coverage)) {
            ++sweep;
          }
        }
        sweeps.push(sweep);
      }

      const endpoint = (index) => (index & 1 ? segments[index >> 1].flight.p2 : segments[index >> 1].flight.p1);
      const distanceCache = new Map();
      const distance = (from, to) => {
        const lo = Math.min(from, to);
        const hi = Math.max(from, to);
        const key = `${lo}:${hi}`;
        if (distanceCache.has(key)) {
          return distanceCache.get(key);
        }
        const path = this.shortestPath(endpoint(from), endpoint(to));
        let length = path.length === 0 ? Infinity : 0;
        for (let i = 1; i < path.length; ++i) {
          length += ptDist(path[i - 1], path[i]);
        }
        distanceCache.set(key, length);
        return length;
      };

      const MAX_PASSES = 4;
      const SEARCH_WINDOW = 64;
      for (let pass = 0; pass < MAX_PASSES; ++pass) {
        let improved = false;
        for (let first = 1; first + 1 < order.length; ++first) {
          const before = order[first - 1] ^ 1;
          const start = order[first];
          const lastCandidate = Math.min(first + SEARCH_WINDOW, order.length - 2);
          for (let last = first; last <= lastCandidate; ++last) {
            if (sweeps[order[last] >> 1] !== sweeps[start >> 1]) {
              break;
            }
            const end = order[last] ^ 1;
            const after = order[last + 1];
            const original = distance(before, start) + distance(end, after);
            const lowerBound = ptDist(endpoint(before), endpoint(end)) + ptDist(endpoint(start), endpoint(after));
            if (
              lowerBound + ROUTING_TOLERANCE >= original ||
              distance(before, end) + distance(start, after) + ROUTING_TOLERANCE >= original
            ) {
              continue;
            }
            // Reverse [first..last] and flip each segment's direction bit
            let l = first;
            let r = last;
            while (l < r) {
              const tmp = order[l];
              order[l] = order[r];
              order[r] = tmp;
              l++;
              r--;
            }
            for (let i = first; i <= last; ++i) {
              order[i] ^= 1;
            }
            improved = true;
            break;
          }
        }
        if (!improved) {
          break;
        }
      }

      const optimized = [];
      for (const index of order) {
        const orig = segments[index >> 1];
        if (index & 1) {
          optimized.push({
            coverage: { p1: orig.coverage.p2, p2: orig.coverage.p1 },
            flight: { p1: orig.flight.p2, p2: orig.flight.p1 },
          });
        } else {
          optimized.push({
            coverage: { p1: orig.coverage.p1, p2: orig.coverage.p2 },
            flight: { p1: orig.flight.p1, p2: orig.flight.p2 },
          });
        }
      }
      return optimized;
    }
  }

  // =========================================================================
  // Core Grid Generation & Obstacle Avoidance Pipeline
  // (Direct port of SurveyComplexItem::_rebuildTransectsPhase1)
  // =========================================================================

  function intersectLinesWithPolygon(lineList, polygon) {
    const resultLines = [];
    for (let i = 0; i < lineList.length; ++i) {
      const line = lineList[i];
      const intersections = [];
      for (let j = 0; j < polygon.length - 1; ++j) {
        const edge = { p1: polygon[j], p2: polygon[j + 1] };
        const hit = segmentIntersection(line, edge);
        if (hit) {
          const exists = intersections.some((p) => ptDist(p, hit.point) < 1e-7);
          if (!exists) {
            intersections.push(hit.point);
          }
        }
      }
      if (intersections.length > 1) {
        let firstPoint = intersections[0];
        let secondPoint = intersections[1];
        let currentMaxDistance = 0;
        for (let a = 0; a < intersections.length; ++a) {
          for (let b = a + 1; b < intersections.length; ++b) {
            const d = ptDist(intersections[a], intersections[b]);
            if (d > currentMaxDistance) {
              firstPoint = intersections[a];
              secondPoint = intersections[b];
              currentMaxDistance = d;
            }
          }
        }
        resultLines.push({ p1: firstPoint, p2: secondPoint });
      }
    }
    return resultLines;
  }

  function adjustLineDirection(lineList) {
    const result = [];
    let firstAngle = 0;
    for (let i = 0; i < lineList.length; ++i) {
      const line = lineList[i];
      const ang = lineAngleDeg(line);
      if (i === 0) {
        firstAngle = ang;
      }
      let diff = Math.abs(ang - firstAngle);
      if (diff > 180) diff = 360 - diff;
      if (diff > 1.0) {
        result.push({ p1: line.p2, p2: line.p1 });
      } else {
        result.push({ p1: line.p1, p2: line.p2 });
      }
    }
    return result;
  }

  function reverseTransectOrder(transects) {
    transects.reverse();
  }

  function reverseInternalTransectPoints(transects) {
    for (let i = 0; i < transects.length; ++i) {
      transects[i].reverse();
    }
  }

  function adjustTransectsToEntryPoint(transects, entryPoint) {
    if (transects.length === 0) return;
    const reversePoints = entryPoint === EntryLocation.BottomLeft || entryPoint === EntryLocation.BottomRight;
    const reverseTransects = entryPoint === EntryLocation.TopRight || entryPoint === EntryLocation.BottomRight;
    if (reversePoints) reverseInternalTransectPoints(transects);
    if (reverseTransects) reverseTransectOrder(transects);
  }

  function optimizeTransectsForShortestDistance(distanceCoord, transects) {
    if (transects.length === 0) return;
    const d = [
      geoDistance(transects[0][0], distanceCoord),
      geoDistance(transects[0][transects[0].length - 1], distanceCoord),
      geoDistance(transects[transects.length - 1][0], distanceCoord),
      geoDistance(transects[transects.length - 1][transects[transects.length - 1].length - 1], distanceCoord),
    ];
    let shortestIndex = 0;
    for (let i = 1; i < 4; ++i) {
      if (d[i] < d[shortestIndex]) shortestIndex = i;
    }
    if (shortestIndex > 1) reverseTransectOrder(transects);
    if (shortestIndex & 1) reverseInternalTransectPoints(transects);
  }

  function buildExclusionAreas(obstacles, proj, gridAngleDeg, clearance) {
    let area = new Area2D([]);
    const expandDist = Math.max(0, clearance) + ROUTING_TOLERANCE;

    for (const obs of obstacles) {
      if (obs.inclusion) continue;
      if (obs.type === 'polygon') {
        if (!Array.isArray(obs.vertices) || obs.vertices.length < 3) continue;
        const localPoly = obs.vertices.map((c) => proj.toLocal(c));
        const polyArea = Area2D.fromPolygon(localPoly);
        if (!polyArea.isEmpty()) {
          area = area.united(polyArea.expanded(expandDist));
        }
      } else if (obs.type === 'circle') {
        if (!obs.center || !Number.isFinite(obs.center.lat) || !Number.isFinite(obs.center.lon)) continue;
        const radius = Number(obs.radius);
        if (!Number.isFinite(radius) || radius <= 0) continue;
        // Circumscribed octagon keeps every chord outside circle + clearance + tolerance
        const expandedRadius = (radius + expandDist) / Math.cos(Math.PI / CIRCLE_SIDES);
        const rotation = Math.PI / CIRCLE_SIDES - (gridAngleDeg * Math.PI) / 180.0;
        const center = proj.toLocal(obs.center);
        const octagon = [];
        for (let v = 0; v < CIRCLE_SIDES; ++v) {
          const angle = rotation + (2.0 * Math.PI * v) / CIRCLE_SIDES;
          octagon.push({
            x: center.x + Math.cos(angle) * expandedRadius,
            y: center.y + Math.sin(angle) * expandedRadius,
          });
        }
        const octArea = Area2D.fromPolygon(octagon);
        if (!octArea.isEmpty()) {
          area = area.united(octArea);
        }
      }
    }
    return area;
  }

  function computePolygonSignedArea(pts) {
    let area2 = 0;
    for (let i = 0; i < pts.length; ++i) {
      const a = pts[i];
      const b = pts[(i + 1) % pts.length];
      area2 += a.x * b.y - b.x * a.y;
    }
    return area2 * 0.5;
  }

  // Displaces each vertex along its exact inward miter bisector by totalOffsets[i]
  // Positive offset = shrink inward; Negative offset = expand outward
  function offsetPolygonVertices(localPolygon, totalOffsets) {
    const n = localPolygon.length;
    const sign = computePolygonSignedArea(localPolygon) >= 0 ? 1 : -1;
    const result = [];
    for (let i = 0; i < n; ++i) {
      const prev = localPolygon[(i - 1 + n) % n];
      const curr = localPolygon[i];
      const next = localPolygon[(i + 1) % n];
      const ePrev = ptSub(curr, prev);
      const eNext = ptSub(next, curr);
      const lPrev = Math.hypot(ePrev.x, ePrev.y);
      const lNext = Math.hypot(eNext.x, eNext.y);
      const d = Number(totalOffsets[i]) || 0;
      if (Math.abs(d) <= 1e-9 || lPrev < 1e-9 || lNext < 1e-9) {
        result.push({ x: curr.x, y: curr.y });
        continue;
      }
      // Inward unit normals for both adjacent edges
      const nPrev = { x: (-ePrev.y / lPrev) * sign, y: (ePrev.x / lPrev) * sign };
      const nNext = { x: (-eNext.y / lNext) * sign, y: (eNext.x / lNext) * sign };
      const bx = nPrev.x + nNext.x;
      const by = nPrev.y + nNext.y;
      const denom = 1.0 + (nPrev.x * nNext.x + nPrev.y * nNext.y);
      let mx;
      let my;
      if (denom < 1e-4) {
        mx = nPrev.x;
        my = nPrev.y;
      } else {
        mx = bx / denom;
        my = by / denom;
        const mLen = Math.hypot(mx, my);
        if (mLen > 2.5) {
          mx = (mx / mLen) * 2.5;
          my = (my / mLen) * 2.5;
        }
      }
      result.push({ x: curr.x + mx * d, y: curr.y + my * d });
    }
    return result;
  }

  function computeAdjustedSurveyArea(localPolygon, boundaryInset, vertexOffsets = []) {
    const n = localPolygon.length;
    const inset = Number(boundaryInset) || 0;
    const offsets = Array.from({ length: n }, (_, i) => Number(vertexOffsets[i]) || 0);
    const hasPerVertex = offsets.some((v) => Math.abs(v) > 1e-6);

    if (Math.abs(inset) <= 1e-6 && !hasPerVertex) {
      return {
        area: Area2D.fromPolygon(localPolygon),
        adjustedVertices: localPolygon,
        isAdjusted: false,
      };
    }

    if (!hasPerVertex) {
      const baseArea = Area2D.fromPolygon(localPolygon);
      const area = inset > 0 ? baseArea.shrunk(inset) : baseArea.expanded(-inset);
      const adjustedVertices = offsetPolygonVertices(localPolygon, offsets.map(() => inset));
      return { area, adjustedVertices, isAdjusted: true };
    }

    const totalOffsets = offsets.map((o) => inset + o);
    const adjustedVertices = offsetPolygonVertices(localPolygon, totalOffsets);
    const signedOrig = computePolygonSignedArea(localPolygon);
    const signedAdj = computePolygonSignedArea(adjustedVertices);

    if (signedOrig * signedAdj <= 0 || Math.abs(signedAdj) < 1.0) {
      return { area: new Area2D([]), adjustedVertices, isAdjusted: true };
    }

    const orientedAdj = signedOrig < 0 ? [...adjustedVertices].reverse() : adjustedVertices;
    const area = Area2D.fromOrientedPolygonPositive(orientedAdj);
    return { area, adjustedVertices, isAdjusted: true };
  }

  function buildSinglePolygonTransects(polygonPoints, options, proj, refly, existingTransects, startTargetCoord = null) {
    if (!polygonPoints || polygonPoints.length < 3) return [];
    const closedPoly = [...polygonPoints, polygonPoints[0]];

    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (const p of polygonPoints) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }
    const width = maxX - minX;
    const height = maxY - minY;
    const boundingCenter = { x: (minX + maxX) * 0.5, y: (minY + maxY) * 0.5 };
    const diagonal = Math.hypot(width, height);
    const maxWidth = diagonal * 1.5;
    if (maxWidth <= 0) return [];

    let gridAngle = clampGridAngle90(options.gridAngle);
    gridAngle += refly ? 90.0 : 0.0;

    let gridSpacing = Number(options.spacing);
    const lineList = [];
    if (!Number.isFinite(gridSpacing) || gridSpacing <= 0) {
      const halfW = maxWidth * 0.5;
      lineList.push({
        p1: rotatePoint({ x: boundingCenter.x, y: boundingCenter.y - halfW }, boundingCenter, gridAngle),
        p2: rotatePoint({ x: boundingCenter.x, y: boundingCenter.y + halfW }, boundingCenter, gridAngle),
      });
    } else {
      if (gridSpacing < diagonal / MAX_TRANSECT_COUNT) {
        gridSpacing = diagonal / MAX_TRANSECT_COUNT;
      }
      const halfW = maxWidth * 0.5;
      let transectX = boundingCenter.x - halfW;
      const transectXMax = transectX + maxWidth;
      while (transectX < transectXMax) {
        lineList.push({
          p1: rotatePoint({ x: transectX, y: boundingCenter.y - halfW }, boundingCenter, gridAngle),
          p2: rotatePoint({ x: transectX, y: boundingCenter.y + halfW }, boundingCenter, gridAngle),
        });
        transectX += gridSpacing;
      }
    }

    let intersectLines = intersectLinesWithPolygon(lineList, closedPoly);
    if (intersectLines.length < 2 && lineList.length > 0) {
      const firstLine = lineList[0];
      const lineCenter = linePointAt(firstLine, 0.5);
      const offset = ptSub(boundingCenter, lineCenter);
      const centerLine = { p1: ptAdd(firstLine.p1, offset), p2: ptAdd(firstLine.p2, offset) };
      intersectLines = intersectLinesWithPolygon([centerLine], closedPoly);
    }

    const resultLines = adjustLineDirection(intersectLines);
    let transects = resultLines.map((line) => [proj.toGeo(line.p1), proj.toGeo(line.p2)]);

    if (!refly && startTargetCoord) {
      optimizeTransectsForShortestDistance(startTargetCoord, transects);
    } else {
      adjustTransectsToEntryPoint(transects, options.entryPoint);
    }

    if (refly && existingTransects.length > 0) {
      const lastTransect = existingTransects[existingTransects.length - 1];
      optimizeTransectsForShortestDistance(lastTransect[lastTransect.length - 1].coord, transects);
    }

    if (options.flyAlternateTransects) {
      const alt = [];
      for (let i = 0; i < transects.length; ++i) {
        if ((i & 1) === 0) alt.push(transects[i]);
      }
      for (let i = transects.length - 1; i > 0; --i) {
        if (i & 1) alt.push(transects[i]);
      }
      transects = alt;
    }

    // Lawnmower pattern
    let reverseVertices = false;
    for (let i = 0; i < transects.length; ++i) {
      if (reverseVertices) {
        transects[i] = [...transects[i]].reverse();
      }
      reverseVertices = !reverseVertices;
    }

    const turnaround = Math.max(0, Number(options.turnaroundDistance) || 0);
    const triggerDist = Math.max(0, Number(options.triggerDistance) || 0);
    const hoverAndCapture = Boolean(options.hoverAndCapture);
    const built = [];

    for (const pair of transects) {
      const entry = pair[0];
      const exit = pair[1];
      const coordInfoTransect = [];
      if (turnaround > 0) {
        const az = geoAzimuth(entry, exit);
        coordInfoTransect.push({
          coord: geoAtDistanceAndAzimuth(entry, -turnaround, az),
          coordType: CoordType.Turnaround,
        });
      }
      coordInfoTransect.push({ coord: entry, coordType: CoordType.SurveyEntry });
      if (hoverAndCapture && triggerDist > 0) {
        const len = geoDistance(entry, exit);
        const az = geoAzimuth(entry, exit);
        for (let d = triggerDist; d < len; d += triggerDist) {
          coordInfoTransect.push({
            coord: geoAtDistanceAndAzimuth(entry, d, az),
            coordType: CoordType.InteriorHoverTrigger,
          });
        }
      }
      coordInfoTransect.push({ coord: exit, coordType: CoordType.SurveyExit });
      if (turnaround > 0) {
        const az = geoAzimuth(exit, entry);
        coordInfoTransect.push({
          coord: geoAtDistanceAndAzimuth(exit, -turnaround, az),
          coordType: CoordType.Turnaround,
        });
      }
      built.push(coordInfoTransect);
    }

    return built;
  }

  /**
   * Main survey planner entry point — faithful port of SurveyComplexItem::_rebuildTransectsPhase1
   *
   * @param {Object} input
   * @param {Array<{lat:number, lon:number}>} input.surveyPolygon - >=3 geo vertices
   * @param {Array<Object>} [input.obstacles=[]] - {type:'polygon', vertices, inclusion?} | {type:'circle', center, radius, inclusion?}
   * @param {Object} [input.options={}]
   * @returns {Object} Plan result with transects, waypoints, segments, expandedObstaclesGeo, stats, error
   */
  function interpTemplate(template, vars) {
    return String(template || '').replace(/\{([a-zA-Z0-9_]+)\}/g, (_, k) =>
      vars && vars[k] !== undefined && vars[k] !== null ? String(vars[k]) : `{${k}}`
    );
  }

  const FALLBACK_EN_PLANNER = Object.freeze({
    minVertices: 'Draw at least 3 vertices to define the survey polygon.',
    insetCollapsed: 'Boundary inset or corner shrink leaves no valid survey area.',
    tooManySegments: 'Exclusion fences create too many survey segments. Increase the transect spacing.',
    noSafePath: 'No safe path connects the survey transects around the exclusion fences.',
    noAreaLeft: 'The exclusion fences leave no survey area to fly.',
    noTransitionPath: 'No safe path connects the Home/RTL point with the survey area around obstacles.',
    coordLabels: {
      surveyEntry: 'Survey Entry',
      surveyExit: 'Survey Exit',
      turnaround: 'Turnaround',
      interiorHoverTrigger: 'Hover & Capture Point',
      interior: 'Obstacle Detour / Transit',
      default: 'Waypoint',
    },
    kml: {
      defaultName: 'Obstacle-Avoiding Survey Route',
      desc: 'Angle: {angle}°, Spacing: {spacing} m, Clearance: {clearance} m, Altitude: {alt} m, Total Distance: {dist} m',
      flightPath: 'Full Flight Path',
      coverageFolder: 'Coverage Transects',
      transectItem: 'Transect #{n}',
      transitFolder: 'Transit & Detour Legs',
      transitItem: 'Transit #{n}',
      waypointsFolder: 'Waypoints',
      surveyArea: 'Survey Area Polygon',
      effectiveSurveyArea: 'Effective Survey Area (Inset)',
      obstaclesFolder: 'Obstacles (Exclusion Fences)',
      obstacleItem: 'Obstacle #{n}',
    },
  });

  function compilePlannerPack(raw) {
    const src = raw || FALLBACK_EN_PLANNER;
    const cl = { ...FALLBACK_EN_PLANNER.coordLabels, ...(src.coordLabels || {}) };
    const kml = { ...FALLBACK_EN_PLANNER.kml, ...(src.kml || {}) };
    return {
      minVertices: src.minVertices || FALLBACK_EN_PLANNER.minVertices,
      insetCollapsed: src.insetCollapsed || FALLBACK_EN_PLANNER.insetCollapsed,
      tooManySegments: src.tooManySegments || FALLBACK_EN_PLANNER.tooManySegments,
      noSafePath: src.noSafePath || FALLBACK_EN_PLANNER.noSafePath,
      noAreaLeft: src.noAreaLeft || FALLBACK_EN_PLANNER.noAreaLeft,
      noTransitionPath: src.noTransitionPath || FALLBACK_EN_PLANNER.noTransitionPath,
      coordLabels: {
        [CoordType.SurveyEntry]: cl.surveyEntry,
        [CoordType.SurveyExit]: cl.surveyExit,
        [CoordType.Turnaround]: cl.turnaround,
        [CoordType.InteriorHoverTrigger]: cl.interiorHoverTrigger,
        [CoordType.Interior]: cl.interior,
        default: cl.default,
      },
      kml: {
        defaultName: kml.defaultName,
        desc: (angle, spacing, clearance, alt, dist) =>
          interpTemplate(kml.desc, { angle, spacing, clearance, alt, dist }),
        flightPath: kml.flightPath,
        coverageFolder: kml.coverageFolder,
        transectItem: (n) => interpTemplate(kml.transectItem, { n }),
        transitFolder: kml.transitFolder,
        transitItem: (n) => interpTemplate(kml.transitItem, { n }),
        waypointsFolder: kml.waypointsFolder,
        surveyArea: kml.surveyArea,
        effectiveSurveyArea: kml.effectiveSurveyArea,
        obstaclesFolder: kml.obstaclesFolder,
        obstacleItem: (n) => interpTemplate(kml.obstacleItem, { n }),
      },
    };
  }

  const plannerPackCache = new Map();

  function registerPlannerLocale(code, plannerData) {
    if (!code || !plannerData) return;
    const norm = String(code).toLowerCase().split(/[-_]/)[0];
    plannerPackCache.set(norm, compilePlannerPack(plannerData));
  }

  if (SurveyLocales && SurveyLocales.locales) {
    for (const [code, pack] of Object.entries(SurveyLocales.locales)) {
      if (pack && pack.planner) registerPlannerLocale(code, pack.planner);
    }
  }
  if (!plannerPackCache.has('en')) {
    plannerPackCache.set('en', compilePlannerPack(FALLBACK_EN_PLANNER));
  }

  function getLangPack(lang) {
    const norm = String(lang || 'en').toLowerCase().split(/[-_]/)[0];
    return plannerPackCache.get(norm) || plannerPackCache.get('en');
  }

  function planSurvey(input) {
    const surveyPolygon = input.surveyPolygon || [];
    const obstacles = input.obstacles || [];
    const opts = {
      lang: 'en',
      gridAngle: 0,
      spacing: 20,
      turnaroundDistance: 0,
      clearance: DEFAULT_OBSTACLE_CLEARANCE,
      boundaryInset: 0,
      vertexOffsets: [],
      startVertexIndex: null,
      entryPoint: EntryLocation.TopLeft,
      refly90Degrees: false,
      flyAlternateTransects: false,
      optimizeOrder: true,
      hoverAndCapture: false,
      triggerDistance: 15,
      altitude: 30,
      speed: 5,
      homePosition: null,
      routeApproach: false,
      routeReturn: false,
      ...(input.options || {}),
    };
    const msg = getLangPack(opts.lang);

    if (surveyPolygon.length < 3) {
      return {
        ok: false,
        errorCode: 'minVertices',
        error: msg.minVertices,
        transects: [],
        waypoints: [],
        coverageSegments: [],
        transitSegments: [],
        expandedObstacleRingsGeo: [],
        effectiveSurveyRingsGeo: [],
        adjustedVerticesGeo: [],
        boundaryAdjusted: false,
        startVertexIndex: null,
        stats: null,
      };
    }

    const origin = surveyPolygon[0];
    const proj = makeLocalProjection(origin);
    const localRawSurveyPoly = surveyPolygon.map((c) => proj.toLocal(c));
    const rawSurveyAreaSqM = Area2D.fromPolygon(localRawSurveyPoly).totalAreaSqMeters();

    // Apply uniform boundary inset + optional per-vertex shrink/expand offsets
    const adjusted = computeAdjustedSurveyArea(localRawSurveyPoly, opts.boundaryInset, opts.vertexOffsets);
    const surveyArea = adjusted.area;
    const effectiveSurveyRingsGeo = surveyArea.rings().map((ring) => ring.map((pt) => proj.toGeo(pt)));
    const adjustedVerticesGeo = adjusted.adjustedVertices.map((pt) => proj.toGeo(pt));

    const validStartVertexIndex =
      Number.isInteger(opts.startVertexIndex) &&
      opts.startVertexIndex >= 0 &&
      opts.startVertexIndex < surveyPolygon.length
        ? opts.startVertexIndex
        : null;

    if (surveyArea.isEmpty() || effectiveSurveyRingsGeo.length === 0) {
      return {
        ok: false,
        errorCode: 'insetCollapsed',
        error: msg.insetCollapsed,
        obstacleAvoidanceActive: false,
        transects: [],
        waypoints: [],
        coverageSegments: [],
        transitSegments: [],
        approachPoints: [],
        departurePoints: [],
        expandedObstacleRingsGeo: [],
        effectiveSurveyRingsGeo: [],
        adjustedVerticesGeo,
        boundaryAdjusted: adjusted.isAdjusted,
        startVertexIndex: validStartVertexIndex,
        stats: null,
      };
    }

    // Choose polygon ring for base transect generation (largest outer ring when adjusted)
    let effectiveLocalPolygon = localRawSurveyPoly;
    if (adjusted.isAdjusted) {
      const rings = surveyArea.rings();
      let bestRing = rings[0];
      let bestArea = Math.abs(computePolygonSignedArea(bestRing));
      for (let i = 1; i < rings.length; ++i) {
        const a = Math.abs(computePolygonSignedArea(rings[i]));
        if (a > bestArea) {
          bestArea = a;
          bestRing = rings[i];
        }
      }
      effectiveLocalPolygon = bestRing;
    }

    const startTargetCoord =
      validStartVertexIndex !== null
        ? adjusted.isAdjusted
          ? adjustedVerticesGeo[validStartVertexIndex]
          : surveyPolygon[validStartVertexIndex]
        : null;

    // Phase 1: Base grid transects (primary + optional refly 90)
    let transects = buildSinglePolygonTransects(effectiveLocalPolygon, opts, proj, false, [], startTargetCoord);
    if (opts.refly90Degrees && transects.length > 0) {
      const reflyTransects = buildSinglePolygonTransects(effectiveLocalPolygon, opts, proj, true, transects, null);
      transects = transects.concat(reflyTransects);
    }

    const activeExclusionObstacles = obstacles.filter((obs) => !obs.inclusion);
    const turnaround = Math.max(0, Number(opts.turnaroundDistance) || 0);
    const flightArea = surveyArea.expanded(turnaround);
    const obstacleArea =
      activeExclusionObstacles.length > 0
        ? buildExclusionAreas(activeExclusionObstacles, proj, opts.gridAngle, opts.clearance)
        : new Area2D([]);

    const expandedObstacleRingsGeo = obstacleArea.rings().map((ring) => ring.map((pt) => proj.toGeo(pt)));

    let obstacleAvoidanceActive = false;
    let obstacleError = '';
    let obstacleErrorCode = '';
    let transitionDistance = 0;
    let unoptimizedDistance = null;

    // Phase 2: _avoidObstacles()
    if (transects.length > 0 && !obstacleArea.isEmpty() && obstacleArea.intersects(flightArea)) {
      obstacleAvoidanceActive = true;
      const coverageArea = surveyArea.subtracted(obstacleArea);
      const routingArea = flightArea.subtracted(obstacleArea);
      const coveragePlanner = new SurveyPathPlanner(coverageArea);
      const routingPlanner = new SurveyPathPlanner(routingArea);

      let segments = [];
      for (const transect of transects) {
        const entry = transect.find((p) => p.coordType === CoordType.SurveyEntry);
        const exit = transect.find((p) => p.coordType === CoordType.SurveyExit);
        if (!entry || !exit) continue;
        const clippedList = coveragePlanner.clip({
          p1: proj.toLocal(entry.coord),
          p2: proj.toLocal(exit.coord),
        });
        for (const coverage of clippedList) {
          const flight = { p1: coverage.p1, p2: coverage.p2 };
          if (turnaround > 0) {
            const covLen = lineLen(coverage);
            if (covLen > GEOMETRY_TOLERANCE) {
              const ext = ptScale(ptSub(coverage.p2, coverage.p1), turnaround / covLen);
              const before = routingPlanner.clip({ p1: ptSub(coverage.p1, ext), p2: coverage.p1 });
              if (before.length > 0 && ptDist(before[before.length - 1].p2, coverage.p1) < GEOMETRY_TOLERANCE) {
                flight.p1 = before[before.length - 1].p1;
              }
              const after = routingPlanner.clip({ p1: coverage.p2, p2: ptAdd(coverage.p2, ext) });
              if (after.length > 0 && ptDist(after[0].p1, coverage.p2) < GEOMETRY_TOLERANCE) {
                flight.p2 = after[0].p2;
              }
            }
          }
          segments.push({ coverage, flight });
          if (segments.length > MAX_TRANSECT_COUNT) {
            obstacleErrorCode = 'tooManySegments';
            obstacleError = msg.tooManySegments;
            transects = [];
            break;
          }
        }
        if (obstacleError) break;
      }

      if (!obstacleError) {
        // Measure unoptimized distance for UI comparison when 2-opt is enabled
        if (!opts.flyAlternateTransects && opts.optimizeOrder && segments.length >= 4) {
          let rawDist = 0;
          let prevEnd = null;
          let rawValid = true;
          for (const seg of segments) {
            if (prevEnd) {
              const p = routingPlanner.shortestPath(prevEnd, seg.flight.p1);
              if (p.length === 0) {
                rawValid = false;
                break;
              }
              for (let k = 1; k < p.length; ++k) rawDist += ptDist(p[k - 1], p[k]);
            }
            rawDist += lineLen(seg.flight);
            prevEnd = seg.flight.p2;
          }
          if (rawValid) unoptimizedDistance = rawDist;
          segments = routingPlanner.optimizeOrder(segments);
        }

        const planned = [];
        let current = null;
        const triggerDist = Math.max(0, Number(opts.triggerDistance) || 0);
        for (const seg of segments) {
          if (planned.length > 0) {
            const path = routingPlanner.shortestPath(current, seg.flight.p1);
            if (path.length === 0) {
              obstacleErrorCode = 'noSafePath';
              obstacleError = msg.noSafePath;
              transects = [];
              break;
            }
            for (let i = 1; i + 1 < path.length; ++i) {
              planned[planned.length - 1].push({
                coord: proj.toGeo(path[i]),
                coordType: CoordType.Interior,
              });
            }
          }
          const transect = [];
          if (turnaround > 0) {
            transect.push({ coord: proj.toGeo(seg.flight.p1), coordType: CoordType.Turnaround });
          }
          const entryGeo = proj.toGeo(seg.coverage.p1);
          const exitGeo = proj.toGeo(seg.coverage.p2);
          transect.push({ coord: entryGeo, coordType: CoordType.SurveyEntry });
          if (opts.hoverAndCapture && triggerDist > 0) {
            const len = geoDistance(entryGeo, exitGeo);
            const az = geoAzimuth(entryGeo, exitGeo);
            for (let d = triggerDist; d < len; d += triggerDist) {
              transect.push({
                coord: geoAtDistanceAndAzimuth(entryGeo, d, az),
                coordType: CoordType.InteriorHoverTrigger,
              });
            }
          }
          transect.push({ coord: exitGeo, coordType: CoordType.SurveyExit });
          if (turnaround > 0) {
            transect.push({ coord: proj.toGeo(seg.flight.p2), coordType: CoordType.Turnaround });
          }
          planned.push(transect);
          current = seg.flight.p2;
        }

        if (!obstacleError) {
          if (planned.length === 0) {
            obstacleErrorCode = 'noAreaLeft';
            obstacleError = msg.noAreaLeft;
          }
          transects = planned;
        }
      }
    }

    // Phase 3: _avoidObstacleTransitions() — approach from Home & departure to Home (RTL)
    let approachPoints = [];
    let departurePoints = [];
    if (!obstacleError && transects.length > 0 && opts.homePosition && (opts.routeApproach || opts.routeReturn)) {
      const surveyEntry = transects[0][0].coord;
      const surveyExit = transects[transects.length - 1][transects[transects.length - 1].length - 1].coord;
      const home = opts.homePosition;

      if (!obstacleArea.isEmpty()) {
        const obsBounds = obstacleArea.boundingRect();
        let left = obsBounds.left;
        let right = obsBounds.right;
        let top = obsBounds.top;
        let bottom = obsBounds.bottom;
        for (const coord of [home, surveyEntry, surveyExit]) {
          const pt = proj.toLocal(coord);
          if (pt.x < left) left = pt.x;
          if (pt.x > right) right = pt.x;
          if (pt.y < top) top = pt.y;
          if (pt.y > bottom) bottom = pt.y;
        }
        const margin = Math.max(0, Number(opts.clearance) || DEFAULT_OBSTACLE_CLEARANCE) + ROUTING_TOLERANCE;
        const transitionFlightArea = Area2D.fromRect(left - margin, top - margin, right + margin, bottom + margin);
        const transitionPlanner = new SurveyPathPlanner(transitionFlightArea.subtracted(obstacleArea));

        const approach = opts.routeApproach
          ? transitionPlanner.shortestPath(proj.toLocal(home), proj.toLocal(surveyEntry))
          : [];
        const departure = opts.routeReturn
          ? transitionPlanner.shortestPath(proj.toLocal(surveyExit), proj.toLocal(home))
          : [];

        if ((opts.routeApproach && approach.length === 0) || (opts.routeReturn && departure.length === 0)) {
          obstacleErrorCode = 'noTransitionPath';
          obstacleError = msg.noTransitionPath;
          transects = [];
        } else {
          if (approach.length > 2) {
            obstacleAvoidanceActive = true;
            for (let i = approach.length - 2; i > 0; --i) {
              const coord = proj.toGeo(approach[i]);
              transitionDistance += geoDistance(coord, transects[0][0].coord);
              transects[0].unshift({ coord, coordType: CoordType.Interior });
            }
          }
          if (approach.length >= 2) {
            approachPoints = approach.map((p) => proj.toGeo(p));
          }
          if (departure.length > 2) {
            obstacleAvoidanceActive = true;
            // Include home vertex before RTL (matches SurveyComplexItem.cc:1244)
            for (let i = 1; i < departure.length; ++i) {
              const coord = proj.toGeo(departure[i]);
              const lastT = transects[transects.length - 1];
              transitionDistance += geoDistance(coord, lastT[lastT.length - 1].coord);
              lastT.push({ coord, coordType: CoordType.Interior });
            }
          }
          if (departure.length >= 2) {
            departurePoints = departure.map((p) => proj.toGeo(p));
          }
        }
      } else {
        if (opts.routeApproach) approachPoints = [home, surveyEntry];
        if (opts.routeReturn) departurePoints = [surveyExit, home];
      }
    }

    if (obstacleError) {
      return {
        ok: false,
        errorCode: obstacleErrorCode,
        error: obstacleError,
        obstacleAvoidanceActive,
        transects: [],
        waypoints: [],
        coverageSegments: [],
        transitSegments: [],
        approachPoints: [],
        departurePoints: [],
        expandedObstacleRingsGeo,
        effectiveSurveyRingsGeo,
        adjustedVerticesGeo,
        boundaryAdjusted: adjusted.isAdjusted,
        startVertexIndex: validStartVertexIndex,
        stats: null,
      };
    }

    // Flatten into ordered waypoints + separate coverage & transit segments for rendering & KML
    const waypoints = [];
    const coverageSegments = [];
    const transitSegments = [];
    let totalDistance = 0;
    let coverageDistance = 0;
    let transitDistance = 0;
    let captureStops = 0;

    let seq = 1;
    for (let tIdx = 0; tIdx < transects.length; ++tIdx) {
      const t = transects[tIdx];
      let inCoverage = false;
      for (let pIdx = 0; pIdx < t.length; ++pIdx) {
        const pt = t[pIdx];
        // Skip duplicate consecutive coordinates (e.g. turnaround collapsed to entry)
        if (waypoints.length > 0) {
          const prev = waypoints[waypoints.length - 1];
          const segDist = geoDistance(prev.coord, pt.coord);
          if (segDist < 1e-4 && prev.coordType === pt.coordType) {
            continue;
          }
          totalDistance += segDist;
          if (inCoverage && (pt.coordType === CoordType.SurveyExit || pt.coordType === CoordType.InteriorHoverTrigger)) {
            coverageDistance += segDist;
            coverageSegments.push([prev.coord, pt.coord]);
          } else {
            transitDistance += segDist;
            transitSegments.push([prev.coord, pt.coord]);
          }
        }

        if (pt.coordType === CoordType.SurveyEntry) {
          inCoverage = true;
          captureStops++;
        } else if (pt.coordType === CoordType.InteriorHoverTrigger) {
          captureStops++;
        } else if (pt.coordType === CoordType.SurveyExit) {
          inCoverage = false;
          captureStops++;
        }

        waypoints.push({
          seq: seq++,
          coord: pt.coord,
          coordType: pt.coordType,
          transectIndex: tIdx,
          altitude: opts.altitude,
        });
      }
    }

    // Camera shots calculation (matches SurveyComplexItem::_recalcCameraShots)
    const triggerDist = Math.max(0, Number(opts.triggerDistance) || 0);
    let cameraShots = 0;
    if (triggerDist > 0) {
      if (opts.hoverAndCapture) {
        cameraShots = captureStops;
      } else {
        for (const t of transects) {
          const entry = t.find((p) => p.coordType === CoordType.SurveyEntry);
          const exit = t.find((p) => p.coordType === CoordType.SurveyExit);
          if (entry && exit) {
            cameraShots += Math.ceil(geoDistance(entry.coord, exit.coord) / triggerDist);
          }
        }
      }
    }

    const hoverDelaySeconds = opts.hoverAndCapture ? captureStops * 1.0 : 0;
    const speed = Math.max(0.5, Number(opts.speed) || 5);
    const estimatedTimeSeconds = totalDistance / speed + hoverDelaySeconds;
    const surveyAreaSqM = surveyArea.totalAreaSqMeters();
    const effectiveAreaSqM = obstacleArea.isEmpty()
      ? surveyAreaSqM
      : surveyArea.subtracted(obstacleArea).totalAreaSqMeters();

    const savedBy2Opt =
      unoptimizedDistance !== null && unoptimizedDistance > totalDistance - transitionDistance + 0.1
        ? unoptimizedDistance - (totalDistance - transitionDistance)
        : 0;

    return {
      ok: true,
      error: '',
      obstacleAvoidanceActive,
      transects,
      waypoints,
      coverageSegments,
      transitSegments,
      approachPoints,
      departurePoints,
      expandedObstacleRingsGeo,
      effectiveSurveyRingsGeo,
      adjustedVerticesGeo,
      boundaryAdjusted: adjusted.isAdjusted,
      startVertexIndex: validStartVertexIndex,
      stats: {
        transectCount: transects.length,
        waypointCount: waypoints.length,
        totalDistance,
        coverageDistance,
        transitDistance,
        transitionDistance,
        rawSurveyAreaSqM,
        surveyAreaSqM,
        effectiveAreaSqM,
        cameraShots,
        hoverDelaySeconds,
        estimatedTimeSeconds,
        unoptimizedDistance,
        savedBy2Opt,
        savedBy2OptPercent:
          unoptimizedDistance && savedBy2Opt > 0 ? (savedBy2Opt / unoptimizedDistance) * 100.0 : 0,
      },
    };
  }

  // =========================================================================
  // Automatic Optimal Route Finder (Best Grid Angle + Entry Corner + 2-Opt)
  // =========================================================================

  function normalizeOptimalAngle(angle) {
    let a = Math.round(Number(angle) || 0);
    while (a > 90) a -= 180;
    while (a <= -90) a += 180;
    return a === 0 ? 0 : a;
  }

  function circularAngleDiffDeg(a, b) {
    let d = Math.abs(normalizeOptimalAngle(a) - normalizeOptimalAngle(b));
    if (d > 90) d = 180 - d;
    return d;
  }

  function collectGeometryEdgeAngles(surveyPolygon, obstacles) {
    const angles = [];
    if (!surveyPolygon || surveyPolygon.length < 3) return angles;
    const proj = makeLocalProjection(surveyPolygon[0]);
    const addRingEdges = (ring) => {
      if (!ring || ring.length < 2) return;
      const local = ring.map((c) => proj.toLocal(c));
      for (let i = 0; i < local.length; ++i) {
        const p1 = local[i];
        const p2 = local[(i + 1) % local.length];
        const dx = p2.x - p1.x;
        const dy = p2.y - p1.y;
        if (Math.hypot(dx, dy) > 1e-3) {
          const parallel = normalizeOptimalAngle((Math.atan2(dx, dy) * 180) / Math.PI);
          const perp = normalizeOptimalAngle(parallel + 90);
          angles.push(parallel, perp);
        }
      }
    };
    addRingEdges(surveyPolygon);
    for (const obs of obstacles || []) {
      if (!obs.inclusion && obs.type === 'polygon' && obs.vertices && obs.vertices.length >= 3) {
        addRingEdges(obs.vertices);
      }
    }
    return angles;
  }

  function isBetterCandidate(cand, best) {
    if (!best) return true;
    const dDiff = cand.result.stats.totalDistance - best.result.stats.totalDistance;
    if (Math.abs(dDiff) > 1e-4) return dDiff < 0;
    const tDiff = cand.result.stats.transitDistance - best.result.stats.transitDistance;
    if (Math.abs(tDiff) > 1e-4) return tDiff < 0;
    if (cand.result.stats.waypointCount !== best.result.stats.waypointCount) {
      return cand.result.stats.waypointCount < best.result.stats.waypointCount;
    }
    return Math.abs(cand.angle) < Math.abs(best.angle);
  }

  function findOptimalSurveyPlan(input) {
    const surveyPolygon = input.surveyPolygon || [];
    const obstacles = input.obstacles || [];
    const baseOpts = {
      lang: 'en',
      gridAngle: 0,
      spacing: 20,
      turnaroundDistance: 0,
      clearance: DEFAULT_OBSTACLE_CLEARANCE,
      boundaryInset: 0,
      vertexOffsets: [],
      startVertexIndex: null,
      entryPoint: EntryLocation.TopLeft,
      refly90Degrees: false,
      flyAlternateTransects: false,
      optimizeOrder: true,
      hoverAndCapture: false,
      triggerDistance: 15,
      altitude: 30,
      speed: 5,
      homePosition: null,
      routeApproach: false,
      routeReturn: false,
      ...(input.options || {}),
    };

    const clearStartVertex = Boolean(input.clearStartVertex);
    const optimizeEntry = input.optimizeEntry !== undefined ? Boolean(input.optimizeEntry) : true;
    const coarseStep = Math.max(1, Math.round(Number(input.coarseStep) || 15));
    const fineRadius = Math.max(0, Math.round(input.fineRadius !== undefined ? Number(input.fineRadius) : 7));
    const fineStep = Math.max(1, Math.round(Number(input.fineStep) || 1));

    const effectiveOpts = {
      ...baseOpts,
      startVertexIndex: clearStartVertex ? null : baseOpts.startVertexIndex,
      optimizeOrder: true,
    };

    // Baseline plan using user's current parameters (before angle/2-opt optimization)
    const baseline = planSurvey({ surveyPolygon, obstacles, options: baseOpts });
    const baselineDistance =
      baseline.ok && baseline.stats && baseline.stats.transectCount > 0 ? baseline.stats.totalDistance : null;

    if (surveyPolygon.length < 3) {
      return {
        ok: false,
        bestAngle: normalizeOptimalAngle(baseOpts.gridAngle),
        bestEntryPoint: effectiveOpts.entryPoint,
        bestOptions: effectiveOpts,
        result: baseline,
        baselineDistance: null,
        improvementMeters: 0,
        improvementPercent: 0,
        evaluatedCount: 1,
      };
    }

    const defaultEntry = Number(effectiveOpts.entryPoint) || 0;
    const evalCache = new Map();
    const validCandidates = [];

    const evaluate = (angleDeg, entryPoint) => {
      const normAngle = normalizeOptimalAngle(angleDeg);
      const normEntry = ((Number(entryPoint) || 0) % 4 + 4) % 4;
      const key = `${normAngle}:${normEntry}`;
      if (evalCache.has(key)) return evalCache.get(key);

      const candOpts = {
        ...effectiveOpts,
        gridAngle: normAngle,
        entryPoint: normEntry,
      };
      const res = planSurvey({ surveyPolygon, obstacles, options: candOpts });
      const entry = { angle: normAngle, entryPoint: normEntry, options: candOpts, result: res };
      evalCache.set(key, entry);
      if (res.ok && res.stats && res.stats.transectCount > 0 && res.stats.coverageDistance > 0) {
        validCandidates.push(entry);
      }
      return entry;
    };

    // Phase 1: Coarse angle sweep + polygon & obstacle edge directions
    const coarseSet = new Set();
    coarseSet.add(normalizeOptimalAngle(baseOpts.gridAngle));
    for (let a = -90 + coarseStep; a <= 90; a += coarseStep) {
      coarseSet.add(normalizeOptimalAngle(a));
    }
    coarseSet.add(0);
    coarseSet.add(90);
    for (const edgeAng of collectGeometryEdgeAngles(surveyPolygon, obstacles)) {
      coarseSet.add(edgeAng);
    }

    const coarseList = Array.from(coarseSet).sort((a, b) => a - b);
    for (const ang of coarseList) {
      evaluate(ang, defaultEntry);
    }

    const compareCandidates = (a, b) => (isBetterCandidate(a, b) ? -1 : isBetterCandidate(b, a) ? 1 : 0);

    // Phase 2: Fine 1-degree refinement around top 2 distinct coarse winners
    if (validCandidates.length > 0 && fineRadius > 0) {
      const sortedCoarse = [...validCandidates].sort(compareCandidates);
      const centers = [sortedCoarse[0].angle];
      for (let i = 1; i < sortedCoarse.length && centers.length < 2; ++i) {
        if (circularAngleDiffDeg(sortedCoarse[i].angle, centers[0]) >= 5) {
          centers.push(sortedCoarse[i].angle);
        }
      }
      centers.forEach((center, idx) => {
        const rad = idx === 0 ? fineRadius : Math.min(4, fineRadius);
        for (let d = -rad; d <= rad; d += fineStep) {
          evaluate(center + d, defaultEntry);
        }
      });
    }

    // Phase 3: Entry corner refinement (only when start corner is not pinned and Home approach doesn't override)
    const hasValidStartVertex =
      Number.isInteger(effectiveOpts.startVertexIndex) &&
      effectiveOpts.startVertexIndex >= 0 &&
      effectiveOpts.startVertexIndex < surveyPolygon.length;
    const homeControlsEntry = Boolean(effectiveOpts.homePosition && effectiveOpts.routeApproach);

    if (optimizeEntry && !hasValidStartVertex && !homeControlsEntry && validCandidates.length > 0) {
      const sortedRefined = [...validCandidates].sort(compareCandidates);
      const topAngles = [];
      for (const c of sortedRefined) {
        if (!topAngles.includes(c.angle)) {
          topAngles.push(c.angle);
          if (topAngles.length >= 2) break;
        }
      }
      for (const ang of topAngles) {
        for (let entry = 0; entry < 4; ++entry) {
          evaluate(ang, entry);
        }
      }
    }

    if (validCandidates.length === 0) {
      return {
        ok: false,
        bestAngle: normalizeOptimalAngle(baseOpts.gridAngle),
        bestEntryPoint: defaultEntry,
        bestOptions: effectiveOpts,
        result: baseline,
        baselineDistance,
        improvementMeters: 0,
        improvementPercent: 0,
        evaluatedCount: evalCache.size,
      };
    }

    let best = validCandidates[0];
    for (let i = 1; i < validCandidates.length; ++i) {
      if (isBetterCandidate(validCandidates[i], best)) {
        best = validCandidates[i];
      }
    }

    // Guarantee we never worsen the user's current route due to floating-point ties
    if (baseline.ok && baseline.stats && baseline.stats.totalDistance + 1e-4 < best.result.stats.totalDistance) {
      best = {
        angle: normalizeOptimalAngle(baseOpts.gridAngle),
        entryPoint: defaultEntry,
        options: { ...baseOpts, gridAngle: normalizeOptimalAngle(baseOpts.gridAngle) },
        result: baseline,
      };
    }

    const bestDist = best.result.stats.totalDistance;
    const improvementMeters =
      baselineDistance !== null && baselineDistance > bestDist + 0.05 ? baselineDistance - bestDist : 0;
    const improvementPercent =
      baselineDistance && improvementMeters > 0 ? (improvementMeters / baselineDistance) * 100.0 : 0;

    return {
      ok: true,
      bestAngle: best.angle,
      bestEntryPoint: best.entryPoint,
      bestOptions: best.options,
      result: best.result,
      baselineDistance,
      improvementMeters,
      improvementPercent,
      evaluatedCount: evalCache.size,
    };
  }

  // =========================================================================
  // KML 2.2, QGC .plan, and GeoJSON Exporters + KML Importer
  // =========================================================================

  function escapeXml(str) {
    return String(str)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;')
      .replace(/'/g, '&apos;');
  }

  function formatKmlCoord(coord, alt) {
    return `${coord.lon.toFixed(7)},${coord.lat.toFixed(7)},${Number(alt || 0).toFixed(2)}`;
  }

  function circleToGeoRing(center, radius, sides = 36) {
    const ring = [];
    for (let i = 0; i <= sides; ++i) {
      ring.push(geoAtDistanceAndAzimuth(center, radius, (360.0 * i) / sides));
    }
    return ring;
  }

  function coordTypeLabel(coordType, lang = 'en') {
    const labels = getLangPack(lang).coordLabels;
    return labels[coordType] || labels.default;
  }

  function exportToKML({ name, surveyPolygon, obstacles = [], options = {}, result }) {
    const lang = options.lang || 'en';
    const kmlText = getLangPack(lang).kml;
    const docName = name || kmlText.defaultName;
    const alt = Number(options.altitude) || 30;
    const altMode = 'relativeToGround';
    const lines = [];
    lines.push('<?xml version="1.0" encoding="UTF-8"?>');
    lines.push('<kml xmlns="http://www.opengis.net/kml/2.2">');
    lines.push('  <Document>');
    lines.push(`    <name>${escapeXml(docName)}</name>`);
    lines.push(
      `    <description>${escapeXml(
        kmlText.desc(
          options.gridAngle ?? 0,
          options.spacing ?? 20,
          options.clearance ?? 2,
          alt,
          result?.stats ? result.stats.totalDistance.toFixed(1) : '0.0'
        )
      )}</description>`
    );

    // KML Styles (AABBGGRR format!)
    lines.push(`    <Style id="surveyAreaStyle">
      <LineStyle><color>ffeb9b25</color><width>2.5</width></LineStyle>
      <PolyStyle><color>28eb9b25</color></PolyStyle>
    </Style>
    <Style id="obstacleStyle">
      <LineStyle><color>ff4444ef</color><width>2.5</width></LineStyle>
      <PolyStyle><color>554444ef</color></PolyStyle>
    </Style>
    <Style id="clearanceStyle">
      <LineStyle><color>9900a5ff</color><width>1.5</width></LineStyle>
      <PolyStyle><color>1800a5ff</color></PolyStyle>
    </Style>
    <Style id="flightPathStyle">
      <LineStyle><color>ff24d4ff</color><width>3.5</width></LineStyle>
    </Style>
    <Style id="coverageStyle">
      <LineStyle><color>ff15ccfa</color><width>4</width></LineStyle>
    </Style>
    <Style id="transitStyle">
      <LineStyle><color>fffae538</color><width>2.5</width></LineStyle>
    </Style>
    <Style id="waypointStyle">
      <IconStyle>
        <color>ff15ccfa</color>
        <scale>0.75</scale>
        <Icon><href>http://maps.google.com/mapfiles/kml/paddle/wht-blank.png</href></Icon>
      </IconStyle>
      <LabelStyle><scale>0.8</scale></LabelStyle>
    </Style>
    <Style id="detourWaypointStyle">
      <IconStyle>
        <color>fffae538</color>
        <scale>0.8</scale>
        <Icon><href>http://maps.google.com/mapfiles/kml/paddle/blu-circle.png</href></Icon>
      </IconStyle>
      <LabelStyle><scale>0.8</scale></LabelStyle>
    </Style>`);

    // 1. Full Flight Path
    if (result && result.waypoints && result.waypoints.length >= 2) {
      const fullCoords = [];
      if (options.homePosition && options.routeApproach && !coordsEqual(options.homePosition, result.waypoints[0].coord)) {
        fullCoords.push(formatKmlCoord(options.homePosition, alt));
      }
      for (const wp of result.waypoints) {
        fullCoords.push(formatKmlCoord(wp.coord, alt));
      }
      if (
        options.homePosition &&
        options.routeReturn &&
        !coordsEqual(options.homePosition, result.waypoints[result.waypoints.length - 1].coord)
      ) {
        fullCoords.push(formatKmlCoord(options.homePosition, alt));
      }
      lines.push('    <Placemark>');
      lines.push(`      <name>${escapeXml(kmlText.flightPath)}</name>`);
      lines.push('      <styleUrl>#flightPathStyle</styleUrl>');
      lines.push('      <LineString>');
      lines.push('        <tessellate>1</tessellate>');
      lines.push(`        <altitudeMode>${altMode}</altitudeMode>`);
      lines.push(`        <coordinates>${fullCoords.join(' ')}</coordinates>`);
      lines.push('      </LineString>');
      lines.push('    </Placemark>');
    }

    // 2. Coverage Transects Folder
    if (result && result.coverageSegments && result.coverageSegments.length > 0) {
      lines.push('    <Folder>');
      lines.push(`      <name>${escapeXml(kmlText.coverageFolder)}</name>`);
      result.coverageSegments.forEach((seg, idx) => {
        lines.push('      <Placemark>');
        lines.push(`        <name>${escapeXml(kmlText.transectItem(idx + 1))}</name>`);
        lines.push('        <styleUrl>#coverageStyle</styleUrl>');
        lines.push('        <LineString>');
        lines.push('          <tessellate>1</tessellate>');
        lines.push(`          <altitudeMode>${altMode}</altitudeMode>`);
        lines.push(`          <coordinates>${formatKmlCoord(seg[0], alt)} ${formatKmlCoord(seg[1], alt)}</coordinates>`);
        lines.push('        </LineString>');
        lines.push('      </Placemark>');
      });
      lines.push('    </Folder>');
    }

    // 3. Transit / Detour Legs Folder
    if (result && result.transitSegments && result.transitSegments.length > 0) {
      lines.push('    <Folder>');
      lines.push(`      <name>${escapeXml(kmlText.transitFolder)}</name>`);
      result.transitSegments.forEach((seg, idx) => {
        lines.push('      <Placemark>');
        lines.push(`        <name>${escapeXml(kmlText.transitItem(idx + 1))}</name>`);
        lines.push('        <styleUrl>#transitStyle</styleUrl>');
        lines.push('        <LineString>');
        lines.push('          <tessellate>1</tessellate>');
        lines.push(`          <altitudeMode>${altMode}</altitudeMode>`);
        lines.push(`          <coordinates>${formatKmlCoord(seg[0], alt)} ${formatKmlCoord(seg[1], alt)}</coordinates>`);
        lines.push('        </LineString>');
        lines.push('      </Placemark>');
      });
      lines.push('    </Folder>');
    }

    // 4. Numbered Waypoints Folder
    if (result && result.waypoints && result.waypoints.length > 0) {
      lines.push('    <Folder>');
      lines.push(`      <name>${escapeXml(kmlText.waypointsFolder)}</name>`);
      for (const wp of result.waypoints) {
        const styleId = wp.coordType === CoordType.Interior ? '#detourWaypointStyle' : '#waypointStyle';
        lines.push('      <Placemark>');
        lines.push(`        <name>WP ${wp.seq}</name>`);
        lines.push(`        <description>${escapeXml(coordTypeLabel(wp.coordType, lang))}</description>`);
        lines.push(`        <styleUrl>${styleId}</styleUrl>`);
        lines.push('        <Point>');
        lines.push(`          <altitudeMode>${altMode}</altitudeMode>`);
        lines.push(`          <coordinates>${formatKmlCoord(wp.coord, alt)}</coordinates>`);
        lines.push('        </Point>');
        lines.push('      </Placemark>');
      }
      lines.push('    </Folder>');
    }

    // 5. Survey Area Polygon (and effective inset boundary if adjusted)
    if (surveyPolygon && surveyPolygon.length >= 3) {
      const closed = [...surveyPolygon, surveyPolygon[0]].map((c) => formatKmlCoord(c, 0)).join(' ');
      lines.push('    <Placemark>');
      lines.push(`      <name>${escapeXml(kmlText.surveyArea)}</name>`);
      lines.push('      <styleUrl>#surveyAreaStyle</styleUrl>');
      lines.push('      <Polygon>');
      lines.push('        <tessellate>1</tessellate>');
      lines.push('        <outerBoundaryIs><LinearRing>');
      lines.push(`          <coordinates>${closed}</coordinates>`);
      lines.push('        </LinearRing></outerBoundaryIs>');
      lines.push('      </Polygon>');
      lines.push('    </Placemark>');
    }

    if (result && result.boundaryAdjusted && result.effectiveSurveyRingsGeo && result.effectiveSurveyRingsGeo.length > 0) {
      for (const ring of result.effectiveSurveyRingsGeo) {
        if (ring.length < 3) continue;
        const closed = [...ring, ring[0]].map((c) => formatKmlCoord(c, 0)).join(' ');
        lines.push('    <Placemark>');
        lines.push(`      <name>${escapeXml(kmlText.effectiveSurveyArea)}</name>`);
        lines.push('      <styleUrl>#clearanceStyle</styleUrl>');
        lines.push('      <Polygon>');
        lines.push('        <tessellate>1</tessellate>');
        lines.push('        <outerBoundaryIs><LinearRing>');
        lines.push(`          <coordinates>${closed}</coordinates>`);
        lines.push('        </LinearRing></outerBoundaryIs>');
        lines.push('      </Polygon>');
        lines.push('    </Placemark>');
      }
    }

    // 6. Obstacles Folder
    if (obstacles.length > 0) {
      lines.push('    <Folder>');
      lines.push(`      <name>${escapeXml(kmlText.obstaclesFolder)}</name>`);
      obstacles.forEach((obs, idx) => {
        let ring = null;
        if (obs.type === 'polygon' && obs.vertices && obs.vertices.length >= 3) {
          ring = [...obs.vertices, obs.vertices[0]];
        } else if (obs.type === 'circle' && obs.center && obs.radius > 0) {
          ring = circleToGeoRing(obs.center, obs.radius, 36);
        }
        if (!ring) return;
        lines.push('      <Placemark>');
        lines.push(`        <name>${escapeXml(obs.name || kmlText.obstacleItem(idx + 1))}</name>`);
        lines.push('        <styleUrl>#obstacleStyle</styleUrl>');
        lines.push('        <Polygon>');
        lines.push('          <tessellate>1</tessellate>');
        lines.push('          <outerBoundaryIs><LinearRing>');
        lines.push(`            <coordinates>${ring.map((c) => formatKmlCoord(c, 0)).join(' ')}</coordinates>`);
        lines.push('          </LinearRing></outerBoundaryIs>');
        lines.push('        </Polygon>');
        lines.push('      </Placemark>');
      });
      lines.push('    </Folder>');
    }

    lines.push('  </Document>');
    lines.push('</kml>');
    return lines.join('\n');
  }

  function exportToQGCPlan({ surveyPolygon, obstacles = [], options = {}, result }) {
    const alt = Number(options.altitude) || 30;
    const items = [];
    let doJumpId = 1;
    let triggerActive = false;
    const triggerDist = Math.max(0, Number(options.triggerDistance) || 0);

    const addWaypoint = (coord, holdSec = 0) => {
      items.push({
        AMSLAltAboveTerrain: null,
        Altitude: alt,
        AltitudeMode: 1,
        autoContinue: true,
        command: 16, // MAV_CMD_NAV_WAYPOINT
        doJumpId: doJumpId++,
        frame: 3, // MAV_FRAME_GLOBAL_RELATIVE_ALT
        params: [holdSec, 0, 0, null, coord.lat, coord.lon, alt],
        type: 'SimpleItem',
      });
    };

    const addTriggerDist = (dist) => {
      items.push({
        autoContinue: true,
        command: 206, // MAV_CMD_DO_SET_CAM_TRIGG_DIST
        doJumpId: doJumpId++,
        frame: 2,
        params: [dist, 0, 1, 0, 0, 0, 0],
        type: 'SimpleItem',
      });
    };

    if (result && result.waypoints) {
      for (const wp of result.waypoints) {
        const isHold =
          options.hoverAndCapture &&
          (wp.coordType === CoordType.SurveyEntry ||
            wp.coordType === CoordType.SurveyExit ||
            wp.coordType === CoordType.InteriorHoverTrigger);
        addWaypoint(wp.coord, isHold ? 1 : 0);
        if (!options.hoverAndCapture && triggerDist > 0) {
          if (wp.coordType === CoordType.SurveyEntry && !triggerActive) {
            addTriggerDist(triggerDist);
            triggerActive = true;
          } else if (wp.coordType === CoordType.SurveyExit && triggerActive) {
            addTriggerDist(0);
            triggerActive = false;
          }
        }
      }
      if (triggerActive) {
        addTriggerDist(0);
      }
      if (options.homePosition && options.routeReturn) {
        items.push({
          autoContinue: true,
          command: 20, // MAV_CMD_NAV_RETURN_TO_LAUNCH
          doJumpId: doJumpId++,
          frame: 2,
          params: [0, 0, 0, 0, 0, 0, 0],
          type: 'SimpleItem',
        });
      }
    }

    const fencePolygons = obstacles
      .filter((o) => o.type === 'polygon' && o.vertices && o.vertices.length >= 3)
      .map((o) => ({
        inclusion: Boolean(o.inclusion),
        polygon: o.vertices.map((c) => [c.lat, c.lon]),
        version: 1,
      }));
    const fenceCircles = obstacles
      .filter((o) => o.type === 'circle' && o.center && o.radius > 0)
      .map((o) => ({
        circle: { center: [o.center.lat, o.center.lon], radius: o.radius },
        inclusion: Boolean(o.inclusion),
        version: 1,
      }));

    const home = options.homePosition || (surveyPolygon[0] ? surveyPolygon[0] : { lat: 0, lon: 0 });
    return JSON.stringify(
      {
        fileType: 'Plan',
        geoFence: { circles: fenceCircles, polygons: fencePolygons, version: 2 },
        groundStation: 'SurveyObstacleWeb',
        mission: {
          cruiseSpeed: Number(options.speed) || 5,
          firmwareType: 12,
          globalPlanAltitudeMode: 1,
          hoverSpeed: Number(options.speed) || 5,
          items,
          plannedHomePosition: [home.lat, home.lon, alt],
          vehicleType: 2,
          version: 2,
        },
        rallyPoints: { points: [], version: 2 },
        version: 1,
      },
      null,
      2
    );
  }

  function exportToGeoJSON({ surveyPolygon, obstacles = [], options = {}, result }) {
    const features = [];
    if (surveyPolygon && surveyPolygon.length >= 3) {
      features.push({
        type: 'Feature',
        properties: { role: 'surveyArea' },
        geometry: {
          type: 'Polygon',
          coordinates: [[...surveyPolygon, surveyPolygon[0]].map((c) => [c.lon, c.lat])],
        },
      });
    }
    const obsFallback = getLangPack(options.lang || 'en').kml.obstacleItem;
    obstacles.forEach((obs, idx) => {
      const ring =
        obs.type === 'polygon' && obs.vertices?.length >= 3
          ? [...obs.vertices, obs.vertices[0]]
          : obs.type === 'circle' && obs.center && obs.radius > 0
          ? circleToGeoRing(obs.center, obs.radius, 36)
          : null;
      if (ring) {
        features.push({
          type: 'Feature',
          properties: { role: 'obstacle', type: obs.type, name: obs.name || obsFallback(idx + 1), radius: obs.radius },
          geometry: { type: 'Polygon', coordinates: [ring.map((c) => [c.lon, c.lat])] },
        });
      }
    });
    if (result && result.waypoints && result.waypoints.length >= 2) {
      features.push({
        type: 'Feature',
        properties: { role: 'flightPath', altitude: Number(options.altitude) || 30, ...result.stats },
        geometry: {
          type: 'LineString',
          coordinates: result.waypoints.map((wp) => [wp.coord.lon, wp.coord.lat, wp.altitude]),
        },
      });
      for (const wp of result.waypoints) {
        features.push({
          type: 'Feature',
          properties: { role: 'waypoint', seq: wp.seq, coordType: wp.coordType },
          geometry: { type: 'Point', coordinates: [wp.coord.lon, wp.coord.lat, wp.altitude] },
        });
      }
    }
    return JSON.stringify({ type: 'FeatureCollection', features }, null, 2);
  }

  // Parse polygons from an uploaded KML file (first polygon -> survey, or all polygons returned)
  function parseKMLPolygons(kmlText) {
    const polygons = [];
    const coordBlocks = kmlText.matchAll(/<Polygon[\s\S]*?<coordinates>([\s\S]*?)<\/coordinates>[\s\S]*?<\/Polygon>/gi);
    for (const match of coordBlocks) {
      const raw = match[1].trim();
      const tokens = raw.split(/\s+/);
      const vertices = [];
      for (const tok of tokens) {
        const parts = tok.split(',');
        if (parts.length >= 2) {
          const lon = parseFloat(parts[0]);
          const lat = parseFloat(parts[1]);
          if (Number.isFinite(lat) && Number.isFinite(lon)) {
            vertices.push({ lat, lon });
          }
        }
      }
      // Remove duplicate closing vertex
      if (
        vertices.length > 1 &&
        Math.abs(vertices[0].lat - vertices[vertices.length - 1].lat) < 1e-9 &&
        Math.abs(vertices[0].lon - vertices[vertices.length - 1].lon) < 1e-9
      ) {
        vertices.pop();
      }
      if (vertices.length >= 3) {
        polygons.push(vertices);
      }
    }
    return polygons;
  }

  // =========================================================================
  // Mission Simulation Track Builder & Sampler
  // =========================================================================

  function buildSimulationTrack(result, options = {}) {
    if (!result || !result.ok || !result.waypoints || result.waypoints.length < 2) {
      return null;
    }

    const speed = Math.max(0.5, Number(options.speed) || 6);
    const hoverAndCapture = Boolean(options.hoverAndCapture);
    const home = options.homePosition || null;
    const rawPoints = [];

    const firstWp = result.waypoints[0];
    const lastWp = result.waypoints[result.waypoints.length - 1];

    if (home && options.routeApproach && geoDistance(home, firstWp.coord) > 0.05) {
      rawPoints.push({
        coord: home,
        label: 'Home',
        seq: 0,
        coordType: CoordType.Interior,
        role: 'home-start',
        isSurveyBody: false,
      });
    }

    // Find first and last non-interior survey indices to label approach/return legs accurately
    let firstBodyIdx = 0;
    while (firstBodyIdx < result.waypoints.length && result.waypoints[firstBodyIdx].coordType === CoordType.Interior) {
      firstBodyIdx++;
    }
    let lastBodyIdx = result.waypoints.length - 1;
    while (lastBodyIdx >= 0 && result.waypoints[lastBodyIdx].coordType === CoordType.Interior) {
      lastBodyIdx--;
    }

    for (let i = 0; i < result.waypoints.length; ++i) {
      const wp = result.waypoints[i];
      rawPoints.push({
        coord: wp.coord,
        label: `WP ${wp.seq}`,
        seq: wp.seq,
        coordType: wp.coordType,
        role: i < firstBodyIdx ? 'approach-wp' : i > lastBodyIdx ? 'return-wp' : 'waypoint',
        isSurveyBody: i >= firstBodyIdx && i <= lastBodyIdx,
      });
    }

    if (home && options.routeReturn && geoDistance(lastWp.coord, home) > 0.05) {
      rawPoints.push({
        coord: home,
        label: 'Home (RTL)',
        seq: lastWp.seq + 1,
        coordType: CoordType.Interior,
        role: 'home-end',
        isSurveyBody: false,
      });
    }

    if (rawPoints.length < 2) {
      return null;
    }

    const points = [];
    const legs = [];
    let cumDist = 0;
    let cumTime = 0;
    let inCoverage = false;

    for (let i = 0; i < rawPoints.length; ++i) {
      const rp = rawPoints[i];
      if (i > 0) {
        const prev = points[points.length - 1];
        const dist = geoDistance(prev.coord, rp.coord);
        const bearing = dist > 1e-4 ? geoAzimuth(prev.coord, rp.coord) : legs.length > 0 ? legs[legs.length - 1].bearing : 0;
        const travelTime = dist / speed;

        let phase = 'detour';
        if (prev.role === 'home-start' || prev.role === 'approach-wp' || rp.role === 'approach-wp') {
          phase = 'approach';
        } else if (rp.role === 'home-end' || prev.role === 'return-wp' || rp.role === 'return-wp') {
          phase = 'return';
        } else if (
          inCoverage &&
          (rp.coordType === CoordType.SurveyExit || rp.coordType === CoordType.InteriorHoverTrigger)
        ) {
          phase = 'coverage';
        } else if (
          (prev.coordType === CoordType.Turnaround && rp.coordType === CoordType.SurveyEntry) ||
          (prev.coordType === CoordType.SurveyExit && rp.coordType === CoordType.Turnaround)
        ) {
          phase = 'turnaround';
        } else {
          phase = 'detour';
        }

        const startDist = cumDist;
        const startTime = cumTime;
        cumDist += dist;
        cumTime += travelTime;

        const isCaptureStop =
          hoverAndCapture &&
          (rp.coordType === CoordType.SurveyEntry ||
            rp.coordType === CoordType.SurveyExit ||
            rp.coordType === CoordType.InteriorHoverTrigger);
        const holdSeconds = isCaptureStop ? 1.0 : 0;

        const node = {
          ...rp,
          index: i,
          cumulativeDistance: cumDist,
          arrivalTime: cumTime,
          departureTime: cumTime + holdSeconds,
          holdSeconds,
        };
        points.push(node);

        legs.push({
          index: legs.length,
          from: prev,
          to: node,
          distance: dist,
          bearing,
          phase,
          startDistance: startDist,
          endDistance: cumDist,
          startTime,
          endTime: cumTime,
        });

        cumTime += holdSeconds;
      } else {
        const isFirstCapture = hoverAndCapture && rp.coordType === CoordType.SurveyEntry;
        const holdSeconds = isFirstCapture ? 1.0 : 0;
        points.push({
          ...rp,
          index: 0,
          cumulativeDistance: 0,
          arrivalTime: 0,
          departureTime: holdSeconds,
          holdSeconds,
        });
        cumTime += holdSeconds;
      }

      if (rp.coordType === CoordType.SurveyEntry) {
        inCoverage = true;
      } else if (rp.coordType === CoordType.SurveyExit) {
        inCoverage = false;
      }
    }

    return {
      points,
      legs,
      speed,
      totalDistance: cumDist,
      totalTime: cumTime,
    };
  }

  function sampleSimulationTrack(track, rawTimeSec) {
    if (!track || track.legs.length === 0) return null;
    const timeSec = Math.max(0, Math.min(track.totalTime, Number(rawTimeSec) || 0));

    // Check if currently holding at a hover-capture point
    for (let i = 0; i < track.points.length; ++i) {
      const pt = track.points[i];
      if (pt.holdSeconds > 0 && timeSec >= pt.arrivalTime && timeSec < pt.departureTime) {
        const legRef = i < track.legs.length ? track.legs[i] : track.legs[track.legs.length - 1];
        return {
          coord: pt.coord,
          bearing: legRef.bearing,
          phase: 'hover',
          holding: true,
          legIndex: Math.min(i, track.legs.length - 1),
          leg: legRef,
          legProgress: i < track.legs.length ? 0 : 1,
          traveledDistance: pt.cumulativeDistance,
          elapsedTime: timeSec,
          progress: track.totalTime > 0 ? timeSec / track.totalTime : 0,
          fromPoint: pt,
          toPoint: pt,
        };
      }
    }

    // Find active leg
    let activeLeg = track.legs[track.legs.length - 1];
    for (let i = 0; i < track.legs.length; ++i) {
      const leg = track.legs[i];
      if (timeSec <= leg.endTime + 1e-9) {
        activeLeg = leg;
        break;
      }
    }

    const duration = activeLeg.endTime - activeLeg.startTime;
    const t = duration > 1e-9 ? Math.max(0, Math.min(1, (timeSec - activeLeg.startTime) / duration)) : 1;
    const coord =
      activeLeg.distance > 0.01
        ? geoAtDistanceAndAzimuth(activeLeg.from.coord, activeLeg.distance * t, activeLeg.bearing)
        : {
            lat: activeLeg.from.coord.lat + (activeLeg.to.coord.lat - activeLeg.from.coord.lat) * t,
            lon: activeLeg.from.coord.lon + (activeLeg.to.coord.lon - activeLeg.from.coord.lon) * t,
          };

    return {
      coord,
      bearing: activeLeg.bearing,
      phase: activeLeg.phase,
      holding: false,
      legIndex: activeLeg.index,
      leg: activeLeg,
      legProgress: t,
      traveledDistance: activeLeg.startDistance + activeLeg.distance * t,
      elapsedTime: timeSec,
      progress: track.totalTime > 0 ? timeSec / track.totalTime : 1,
      fromPoint: activeLeg.from,
      toPoint: activeLeg.to,
    };
  }

  return {
    GEOMETRY_TOLERANCE,
    DEFAULT_OBSTACLE_CLEARANCE,
    ROUTING_TOLERANCE,
    CIRCLE_SIDES,
    MAX_TRANSECT_COUNT,
    CoordType,
    EntryLocation,
    makeLocalProjection,
    geoDistance,
    geoAzimuth,
    geoAtDistanceAndAzimuth,
    Area2D,
    SurveyPathPlanner,
    planSurvey,
    findOptimalSurveyPlan,
    buildSimulationTrack,
    sampleSimulationTrack,
    exportToKML,
    exportToQGCPlan,
    exportToGeoJSON,
    parseKMLPolygons,
    circleToGeoRing,
    coordTypeLabel,
    registerPlannerLocale,
  };
});
