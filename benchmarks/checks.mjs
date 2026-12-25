// Route measurements computed without the planner's own geometry code or statistics.
import { pointInPolygon } from './fields.mjs';

function pointSegment(p, a, b) {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const l2 = dx * dx + dy * dy;
  const t = l2 ? Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2)) : 0;
  return Math.hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

const side = (a, b, p) => (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);

function segmentSegment(a, b, c, d) {
  if (side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0) return 0;
  return Math.min(pointSegment(a, c, d), pointSegment(b, c, d), pointSegment(c, a, b), pointSegment(d, a, b));
}

function legToObstacle(a, b, o) {
  if (o.type === 'circle') return pointSegment(o.center, a, b) - o.radius;
  if (pointInPolygon(a, o.vertices)) return 0;
  let best = Infinity;
  o.vertices.forEach((v, i) => {
    best = Math.min(best, segmentSegment(a, b, v, o.vertices[(i + 1) % o.vertices.length]));
  });
  return best;
}

export function measure(result, field, proj) {
  return measurePath(result.waypoints.map((w) => ({ ...proj.toLocal(w.coord), type: w.coordType, transect: w.transectIndex })), field);
}

// `path` holds local points with a waypoint type and the index of the survey line they belong to.
export function measurePath(path, field) {
  let total = 0;
  let connection = 0;
  let coverage = 0;
  let turns = 0;
  let heading = null;
  let clearance = Infinity;
  const lines = [];
  for (let i = 1; i < path.length; ++i) {
    const a = path[i - 1];
    const b = path[i];
    const length = Math.hypot(b.x - a.x, b.y - a.y);
    if (length < 1e-3) continue;
    total += length;
    if (a.type === 'surveyEntry' && b.type === 'surveyExit') {
      coverage += length;
      lines.push([a, b]);
    }
    // Survey lines and their turnaround extensions are flown in any order. The rest is connection.
    const fixed =
      a.transect === b.transect &&
      ((a.type === 'turnaround' && b.type === 'surveyEntry') ||
        (a.type === 'surveyEntry' && b.type === 'surveyExit') ||
        (a.type === 'surveyExit' && b.type === 'turnaround'));
    if (!fixed) connection += length;
    const next = Math.atan2(b.y - a.y, b.x - a.x);
    if (heading !== null && Math.abs(Math.atan2(Math.sin(next - heading), Math.cos(next - heading))) >= Math.PI / 9) ++turns;
    heading = next;
    for (const o of field.obstacles) clearance = Math.min(clearance, legToObstacle(a, b, o));
  }
  return { total, connection, coverage, turns, clearance, lines };
}

// Share of the reachable survey area that lies within half a line spacing of a coverage line.
export function coveredShare(lines, field, samples = 60) {
  const xs = field.survey.map((p) => p.x);
  const ys = field.survey.map((p) => p.y);
  const minX = Math.min(...xs);
  const minY = Math.min(...ys);
  const step = Math.max(Math.max(...xs) - minX, Math.max(...ys) - minY) / samples;
  let free = 0;
  let covered = 0;
  for (let i = 0; i < samples; ++i) {
    for (let j = 0; j < samples; ++j) {
      const p = { x: minX + (i + 0.5) * step, y: minY + (j + 0.5) * step };
      if (!pointInPolygon(p, field.survey)) continue;
      if (field.obstacles.some((o) => legToObstacle(p, p, o) < field.clearance)) continue;
      ++free;
      if (lines.some(([a, b]) => pointSegment(p, a, b) <= field.spacing / 2 + 1e-6)) ++covered;
    }
  }
  return free ? covered / free : 0;
}
