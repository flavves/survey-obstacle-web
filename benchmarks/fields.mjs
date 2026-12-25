// Seeded synthetic survey fields. The same (suite, index, seed) always gives the same field.

export const SHAPES = ['rectangle', 'convex', 'concave'];
export const OBSTACLE_COUNTS = [1, 2, 4, 8];

const ORIGIN = { lat: 39.0, lon: 32.0 };

export function makeRng(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function hash(text) {
  let h = 2166136261;
  for (let i = 0; i < text.length; ++i) h = Math.imul(h ^ text.charCodeAt(i), 16777619);
  return h >>> 0;
}

export function polygonArea(ring) {
  let sum = 0;
  for (let i = 0; i < ring.length; ++i) {
    const a = ring[i];
    const b = ring[(i + 1) % ring.length];
    sum += a.x * b.y - b.x * a.y;
  }
  return Math.abs(sum) / 2;
}

export function pointInPolygon(p, ring) {
  let inside = false;
  for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) {
    const a = ring[i];
    const b = ring[j];
    if (a.y > p.y !== b.y > p.y && p.x < ((b.x - a.x) * (p.y - a.y)) / (b.y - a.y) + a.x) inside = !inside;
  }
  return inside;
}

function rotate(ring, angle) {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  return ring.map((p) => ({ x: p.x * c - p.y * s, y: p.x * s + p.y * c }));
}

// Points at increasing angles on an ellipse are always in convex position.
function ellipsePolygon(rng, count, rx, ry) {
  const step = (2 * Math.PI) / count;
  return Array.from({ length: count }, (_, i) => {
    const a = (i + 0.15 + 0.7 * rng()) * step;
    return { x: rx * Math.cos(a), y: ry * Math.sin(a) };
  });
}

function surveyShape(rng, shape, w, h) {
  if (shape === 'rectangle') return [[0, 0], [w, 0], [w, h], [0, h]].map(([x, y]) => ({ x: x - w / 2, y: y - h / 2 }));
  if (shape === 'convex') return ellipsePolygon(rng, 5 + Math.floor(rng() * 5), w / 2, h / 2);
  const cx = w * (0.35 + 0.3 * rng());
  const cy = h * (0.35 + 0.3 * rng());
  if (rng() < 0.5) {
    // L shape
    return [[0, 0], [w, 0], [w, cy], [cx, cy], [cx, h], [0, h]].map(([x, y]) => ({ x: x - w / 2, y: y - h / 2 }));
  }
  // U shape
  const arm = w * (0.25 + 0.1 * rng());
  return [[0, 0], [w, 0], [w, h], [w - arm, h], [w - arm, cy], [arm, cy], [arm, h], [0, h]].map(([x, y]) => ({
    x: x - w / 2,
    y: y - h / 2,
  }));
}

function obstacleShape(rng, center, scale) {
  const kind = rng();
  if (kind < 1 / 3) return { type: 'circle', center, radius: scale * (0.03 + 0.05 * rng()) };
  const ring =
    kind < 2 / 3
      ? ellipsePolygon(rng, 4 + Math.floor(rng() * 4), scale * (0.04 + 0.06 * rng()), scale * (0.04 + 0.06 * rng()))
      : (() => {
          const l = (scale * (0.2 + 0.25 * rng())) / 2;
          const t = (3 + 5 * rng()) / 2;
          return [{ x: -l, y: -t }, { x: l, y: -t }, { x: l, y: t }, { x: -l, y: t }];
        })();
  return { type: 'polygon', vertices: rotate(ring, rng() * Math.PI).map((p) => ({ x: p.x + center.x, y: p.y + center.y })) };
}

export function longestEdgeAngle(ring) {
  let best = 0;
  let angle = 0;
  for (let i = 0; i < ring.length; ++i) {
    const a = ring[i];
    const b = ring[(i + 1) % ring.length];
    const length = Math.hypot(b.x - a.x, b.y - a.y);
    if (length > best + 1e-9) {
      best = length;
      angle = (Math.atan2(b.x - a.x, b.y - a.y) * 180) / Math.PI;
    }
  }
  while (angle > 90) angle -= 180;
  while (angle <= -90) angle += 180;
  return angle;
}

// Fields cycle through every shape and obstacle count, so each cell gets the same number of samples.
// The small suite uses few, widely spaced lines so that the exact solver can finish.
export function makeField(suite, index, seed = 1) {
  const small = suite === 'exact';
  const rng = makeRng(hash(`${seed}:${suite}:${index}`));
  const shape = SHAPES[index % SHAPES.length];
  const counts = small ? [1, 2, 3] : OBSTACLE_COUNTS;
  const obstacleCount = counts[Math.floor(index / SHAPES.length) % counts.length];
  const size = () => (small ? 80 + 120 * rng() : 150 + 250 * rng());
  const w = size();
  const h = size();
  const survey = rotate(surveyShape(rng, shape, w, h), rng() * Math.PI);
  const scale = Math.sqrt(polygonArea(survey));
  const xs = survey.map((p) => p.x);
  const ys = survey.map((p) => p.y);
  const [minX, maxX, minY, maxY] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
  const obstacles = [];
  while (obstacles.length < obstacleCount) {
    const center = { x: minX + (maxX - minX) * rng(), y: minY + (maxY - minY) * rng() };
    if (pointInPolygon(center, survey)) obstacles.push(obstacleShape(rng, center, scale));
  }
  return {
    id: `${suite}-${index}`,
    shape,
    survey,
    obstacles,
    spacing: small ? 15 + 15 * rng() : 8 + 12 * rng(),
    clearance: 2 + 3 * rng(),
    turnaround: [0, 5, 10][Math.floor(rng() * 3)],
    gridAngle: longestEdgeAngle(survey),
  };
}

export function toPlannerInput(field, planner) {
  const proj = planner.makeLocalProjection(ORIGIN);
  const geo = (p) => proj.toGeo(p);
  return {
    proj,
    input: {
      surveyPolygon: field.survey.map(geo),
      obstacles: field.obstacles.map((o) =>
        o.type === 'circle'
          ? { type: 'circle', center: geo(o.center), radius: o.radius }
          : { type: 'polygon', vertices: o.vertices.map(geo) }
      ),
      options: {
        gridAngle: field.gridAngle,
        spacing: field.spacing,
        clearance: field.clearance,
        turnaroundDistance: field.turnaround,
        triggerDistance: 0,
      },
    },
  };
}
