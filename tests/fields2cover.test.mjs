// The Fields2Cover comparison without its container: task preparation, evaluation and checks.
import assert from 'node:assert/strict';
import test from 'node:test';
import { measurePath } from '../benchmarks/checks.mjs';
import { comparisonField, evaluate, missingConnections, nativePath, prepare, toPolygons } from '../benchmarks/fields2cover/compare.mjs';
import { summarizeComparison } from '../benchmarks/fields2cover/summary.mjs';

const square = (x, y, half, clockwise = false) => {
  const ring = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => ({ x: x + a * half, y: y + b * half }));
  return clockwise ? ring.reverse() : ring;
};

test('holes go to the smallest outer ring around them', () => {
  const polygons = toPolygons([square(0, 0, 50), square(0, 0, 20, true), square(0, 0, 10), square(0, 0, 5, true)]);
  assert.deepEqual(polygons.map((p) => [p[0][1][0], ...p.slice(1).map((hole) => Math.max(...hole.map(([x]) => x)))]), [[10, 5], [50, 20]]);
});

test('tasks describe every segment and the evaluation accepts its own order', () => {
  const task = { suite: 'exact', index: 4, seed: 1 };
  const tasks = prepare(task);
  assert.deepEqual(tasks.map((t) => t.method), ['f2c-order', 'f2c-order-guided', 'f2c-solver-free', 'f2c-solver-fixed']);
  const count = tasks[0].swaths.length;
  assert.equal(tasks[2].costs.length, 2 * count);
  const order = Array.from({ length: count }, (_, i) => 2 * i);
  const backwards = order.map((id) => id ^ 1).reverse();
  const rows = evaluate({ task, answers: [{ method: 'f2c-order', order }, { method: 'f2c-solver-fixed', order: backwards }, { method: 'f2c-solver-free', order: order.slice(1) }] });
  const by = Object.fromEntries(rows.map((r) => [r.method, r]));
  assert.equal(by['f2c-order'].status, 'ok');
  assert.equal(by['f2c-order'].total_m, by['f2c-solver-fixed'].total_m);
  assert.match(by['f2c-solver-free'].status, /every segment/);
  assert.deepEqual(summarizeComparison({ rows, options: {} }).problems, []);
});

test('the free area is given in the same frame as the field', () => {
  const task = { suite: 'plan', index: 0, seed: 1 };
  const { survey } = comparisonField(task);
  const corners = prepare(task)[0].polygons.flat(2);
  // Three corners of this rectangle are clear of obstacles and must appear unchanged.
  const kept = survey.filter((v) => corners.some(([x, y]) => Math.hypot(x - v.x, y - v.y) < 0.01));
  assert.ok(kept.length >= 3, `${kept.length} of ${survey.length} corners found`);
});

test('complete plans are measured from their own connections and swaths', () => {
  const plan = { connections: [[], [[10, 0], [10, 5]]], swaths: [[[[0, 0], [10, 0]]], [[[10, 5], [0, 5]]]], generated: 2, length: 25 };
  const field = { obstacles: [{ type: 'circle', center: { x: 5, y: 2.5 }, radius: 1 }] };
  const m = measurePath(nativePath(plan), field);
  assert.deepEqual([m.total, m.connection, m.coverage, m.turns, m.clearance, m.lines.length], [25, 5, 20, 2, 1.5, 2]);
});

test('an empty connection counts as missing only when the swaths are apart', () => {
  const swaths = [[[[0, 0], [10, 0]]], [[[10, 0], [10, 9]]], [[[0, 9], [0, 1]]]];
  assert.equal(missingConnections({ connections: [[], [], [[10, 9], [0, 9]]], swaths }), 0);
  assert.equal(missingConnections({ connections: [[], [], []], swaths }), 1);
});

test('planning fields have no turnaround extensions', () => {
  assert.equal(comparisonField({ suite: 'plan', index: 3, seed: 1 }).turnaround, 0);
  const rows = evaluate({ task: { suite: 'plan', index: 0, seed: 1 }, answers: [{ method: 'f2c-plan', connections: [[]], swaths: [[[[0, 0], [1, 0]]]], generated: 2, length: 1 }] });
  assert.equal(rows.find((r) => r.method === 'f2c-plan').status, 'flew 1 of 2 swaths');
  const lost = evaluate({ task: { suite: 'plan', index: 0, seed: 1 }, answers: [{ method: 'f2c-plan-cells', connections: [[]], swaths: [[[[0, 0], [1, 0]]]], generated: 1, length: 1, area_change: 892.2 }] });
  assert.equal(lost.find((r) => r.method === 'f2c-plan-cells').status, 'split changed the area by 892 m2');
});
