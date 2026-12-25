import test from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { makeField, makeRng, toPlannerInput } from '../benchmarks/fields.mjs';
import { ORDERINGS, planWithOrdering } from '../benchmarks/ordering.mjs';
import { measure } from '../benchmarks/checks.mjs';
import { runTask } from '../benchmarks/run.mjs';

const planner = createRequire(import.meta.url)('../planner.js');

test('benchmark fields are reproducible from the seed', () => {
  assert.deepEqual(makeField('ordering', 7, 1), makeField('ordering', 7, 1));
  assert.notDeepEqual(makeField('ordering', 7, 1), makeField('ordering', 7, 2));
});

test('benchmark 2-opt matches the planner and every ordering keeps coverage and clearance', () => {
  let compared = 0;
  for (let index = 0; index < 12; ++index) {
    const field = makeField('ordering', index);
    const { proj, input } = toPlannerInput(field, planner);
    const own = planWithOrdering(planner, input, 'okmen');
    if (!own.ok) continue;
    assert.deepEqual(planWithOrdering(planner, input, 'two-opt-routed').waypoints, own.waypoints);
    const reference = measure(own, field, proj);
    for (const name of ['sweep', 'nearest', 'two-opt-straight', 'two-opt-unbounded']) {
      const m = measure(planWithOrdering(planner, input, name), field, proj);
      assert.ok(Math.abs(m.coverage - reference.coverage) < 1e-2, `${field.id} ${name} coverage`);
      assert.ok(m.clearance > field.clearance - 1e-3, `${field.id} ${name} clearance`);
    }
    ++compared;
  }
  assert.ok(compared >= 8);
});

test('exact ordering matches brute force', () => {
  const rng = makeRng(3);
  for (let round = 0; round < 10; ++round) {
    const n = 5;
    const points = Array.from({ length: 2 * n }, () => ({ x: rng() * 100, y: rng() * 100 }));
    const routed = (a, b) => Math.hypot(points[a].x - points[b].x, points[a].y - points[b].y);
    const length = (order) => order.slice(1).reduce((sum, id, i) => sum + routed(order[i] ^ 1, id), 0);
    const search = (order, rest, tail) => {
      if (!rest.length) return length([...order, ...tail]);
      return Math.min(...rest.flatMap((s) => [2 * s, 2 * s + 1].map((id) => search([...order, id], rest.filter((r) => r !== s), tail))));
    };
    assert.ok(Math.abs(length(ORDERINGS['exact-fixed'](n, { routed })) - search([0], [1, 2, 3], [8])) < 1e-9);
    assert.ok(Math.abs(length(ORDERINGS['exact-free'](n, { routed })) - search([], [0, 1, 2, 3, 4], [])) < 1e-9);
  }
});

test('exact ordering keeps every segment when no route connects them', () => {
  // Segments 0 to 2 and 3 to 4 lie in separate regions.
  const routed = (a, b) => ((a >> 1) < 3 === (b >> 1) < 3 ? 1 : Infinity);
  for (const name of ['exact-fixed', 'exact-free']) {
    assert.equal(new Set(ORDERINGS[name](5, { routed }).map((id) => id >> 1)).size, 5, name);
  }
  // This field is cut in two by its obstacles, so every method has to fail.
  const rows = runTask({ suite: 'exact', index: 206, seed: 1, methods: ['sweep', 'okmen', 'exact-fixed', 'exact-free'] });
  assert.deepEqual(rows.map((r) => r.status), Array(4).fill('noSafePath'));
});

test('clearance check catches a route through an obstacle', () => {
  const field = { survey: [], obstacles: [{ type: 'polygon', vertices: [{ x: 4, y: -1 }, { x: 6, y: -1 }, { x: 6, y: 1 }, { x: 4, y: 1 }] }] };
  const route = (y) => ({ waypoints: [[0, y], [10, y]].map(([x, yy], i) => ({ coord: { x, y: yy }, coordType: i ? 'surveyExit' : 'surveyEntry', transectIndex: 0 })) });
  const proj = { toLocal: (p) => p };
  assert.equal(measure(route(0), field, proj).clearance, 0);
  assert.equal(measure(route(4), field, proj).clearance, 3);
});

test('exact solution is never longer than the heuristic', () => {
  for (let index = 0; index < 12; ++index) {
    const rows = runTask({ suite: 'exact', index, seed: 1, methods: ['okmen', 'exact-fixed', 'exact-free'] });
    const [okmen, fixed, free] = rows;
    if (!fixed || okmen.status !== 'ok') continue;
    assert.ok(fixed.total_m <= okmen.total_m + 1e-2);
    assert.ok(free.total_m <= fixed.total_m + 1e-2);
  }
});
