// Segment ordering methods. Each one replaces SurveyPathPlanner.optimizeOrder, so grid generation,
// clipping and detour routing stay identical and only the visiting order and directions differ.
//
// A segment is entered at endpoint id 2i (forward) or 2i+1 (reversed) and left at id ^ 1.

const TOLERANCE = 0.1; // ROUTING_TOLERANCE in planner.js
export const EXACT_LIMIT = 14;

function costs(planner, segments) {
  const endpoint = (id) => (id & 1 ? segments[id >> 1].flight.p2 : segments[id >> 1].flight.p1);
  const straight = (a, b) => Math.hypot(endpoint(a).x - endpoint(b).x, endpoint(a).y - endpoint(b).y);
  const cache = new Map();
  const routed = (a, b) => {
    const key = a < b ? a * 65536 + b : b * 65536 + a;
    let length = cache.get(key);
    if (length === undefined) {
      const path = planner.shortestPath(endpoint(a), endpoint(b));
      length = path.length ? 0 : Infinity;
      for (let i = 1; i < path.length; ++i) length += Math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
      cache.set(key, length);
    }
    return length;
  };
  return { straight, routed };
}

function applyOrder(segments, order) {
  if (order.length !== segments.length || new Set(order.map((id) => id >> 1)).size !== segments.length) {
    throw new Error('An ordering must visit every segment exactly once');
  }
  const flip = (line) => ({ p1: line.p2, p2: line.p1 });
  return order.map((id) => {
    const s = segments[id >> 1];
    return id & 1 ? { coverage: flip(s.coverage), flight: flip(s.flight) } : s;
  });
}

function twoOpt(count, cost, straight, { passes, window }) {
  const order = Array.from({ length: count }, (_, i) => i * 2);
  for (let pass = 0; pass < passes; ++pass) {
    let improved = false;
    for (let first = 1; first + 1 < count; ++first) {
      const before = order[first - 1] ^ 1;
      const start = order[first];
      const stop = Math.min(first + window, count - 2);
      for (let last = first; last <= stop; ++last) {
        const end = order[last] ^ 1;
        const after = order[last + 1];
        const old = cost(before, start) + cost(end, after);
        if (straight(before, end) + straight(start, after) + TOLERANCE >= old) continue;
        if (cost(before, end) + cost(start, after) + TOLERANCE >= old) continue;
        const flipped = order.slice(first, last + 1).reverse();
        for (let i = 0; i < flipped.length; ++i) order[first + i] = flipped[i] ^ 1;
        improved = true;
        break;
      }
    }
    if (!improved) break;
  }
  return order;
}

function nearestNeighbour(count, { routed, straight }) {
  const order = [0];
  const left = new Set(Array.from({ length: count - 2 }, (_, i) => i + 1));
  while (left.size) {
    const from = order[order.length - 1] ^ 1;
    const candidates = [...left].flatMap((i) => [2 * i, 2 * i + 1]).sort((a, b) => straight(from, a) - straight(from, b));
    let best = candidates[0];
    let bestCost = Infinity;
    for (const id of candidates) {
      if (straight(from, id) >= bestCost) break;
      const c = routed(from, id);
      if (c < bestCost) {
        bestCost = c;
        best = id;
      }
    }
    order.push(best);
    left.delete(best >> 1);
  }
  order.push((count - 1) * 2);
  return order;
}

// Held-Karp dynamic program over (visited set, last segment, direction).
function exact(count, { routed }, fixedEnds) {
  const nodes = fixedEnds ? count - 2 : count;
  const base = fixedEnds ? 1 : 0;
  const ids = Array.from({ length: 2 * nodes }, (_, k) => 2 * base + k);
  const width = 2 * nodes;
  const jump = ids.map((a) => ids.map((b) => (a >> 1 === b >> 1 ? Infinity : routed(a ^ 1, b))));
  const full = (1 << nodes) - 1;
  const best = new Float64Array((full + 1) * width).fill(Infinity);
  const parent = new Int16Array((full + 1) * width).fill(-1);
  for (let k = 0; k < width; ++k) best[(1 << (k >> 1)) * width + k] = fixedEnds ? routed(1, ids[k]) : 0;
  for (let set = 1; set <= full; ++set) {
    for (let k = 0; k < width; ++k) {
      const value = best[set * width + k];
      if (value === Infinity) continue;
      for (let n = 0; n < width; ++n) {
        const bit = 1 << (n >> 1);
        if (set & bit) continue;
        const slot = (set | bit) * width + n;
        const next = value + jump[k][n];
        if (next < best[slot]) {
          best[slot] = next;
          parent[slot] = k;
        }
      }
    }
  }
  let at = 0;
  let bestTotal = Infinity;
  for (let k = 0; k < width; ++k) {
    const total = best[full * width + k] + (fixedEnds ? routed(ids[k] ^ 1, (count - 1) * 2) : 0);
    if (total < bestTotal) {
      bestTotal = total;
      at = k;
    }
  }
  // No order connects every segment: return a complete one so that the planner reports the failure.
  if (bestTotal === Infinity) return Array.from({ length: count }, (_, i) => i * 2);
  const order = [];
  for (let set = full, k = at; k >= 0; ) {
    order.unshift(ids[k]);
    const previous = parent[set * width + k];
    set &= ~(1 << (k >> 1));
    k = previous;
  }
  return fixedEnds ? [0, ...order, (count - 1) * 2] : order;
}

const BOUNDS = { passes: 4, window: 64 };

// `null` keeps the planner's own implementation. `okmen-free` also turns on its free endpoints.
export const ORDERINGS = {
  sweep: (n) => Array.from({ length: n }, (_, i) => i * 2),
  nearest: (n, c) => nearestNeighbour(n, c),
  'two-opt-straight': (n, c) => twoOpt(n, c.straight, c.straight, BOUNDS),
  okmen: null,
  'okmen-free': null,
  'two-opt-routed': (n, c) => twoOpt(n, c.routed, c.straight, BOUNDS),
  'two-opt-unbounded': (n, c) => twoOpt(n, c.routed, c.straight, { passes: 1000, window: Infinity }),
  'exact-fixed': (n, c) => exact(n, c, true),
  'exact-free': (n, c) => exact(n, c, false),
};

// `ordering` is a name from ORDERINGS or a function (count, costs, segments, routingPlanner) => order.
export function planWithOrdering(planner, input, ordering) {
  const method = typeof ordering === 'function' ? ordering : ORDERINGS[ordering];
  if (method === undefined) throw new Error(`Unknown ordering: ${ordering}`);
  const prototype = planner.SurveyPathPlanner.prototype;
  const original = prototype.optimizeOrder;
  if (method) {
    prototype.optimizeOrder = function (segments) {
      if (segments.length < 4) return segments;
      return applyOrder(segments, method(segments.length, costs(this, segments), segments, this));
    };
  }
  try {
    return planner.planSurvey({ ...input, options: { ...input.options, optimizeOrder: true, freeEndpoints: ordering === 'okmen-free' } });
  } finally {
    prototype.optimizeOrder = original;
  }
}
